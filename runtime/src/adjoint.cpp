#include "freedyn2/adjoint.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <stdexcept>

#include "fd_adjoint_registry.h"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace fd {

namespace {

struct AdjointPlugin {
  const fd_adjoint_type* types;
  int n;
};
std::map<std::string, AdjointPlugin>& adjoint_plugins() {
  static std::map<std::string, AdjointPlugin> p;  // by path
  return p;
}

void* open_library(const std::string& path, std::string& err) {
#ifdef _WIN32
  void* h = reinterpret_cast<void*>(LoadLibraryA(path.c_str()));
  if (!h) err = "LoadLibrary failed, error " + std::to_string(GetLastError());
  return h;
#else
  void* h = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
  if (!h) err = dlerror();
  return h;
#endif
}

void* symbol(void* h, const char* name) {
#ifdef _WIN32
  return reinterpret_cast<void*>(GetProcAddress(static_cast<HMODULE>(h), name));
#else
  return dlsym(h, name);
#endif
}

const fd_adjoint_type* find_adjoint_type(const std::string& name) {
  for (int i = 0; i < fd_n_adjoint_types; ++i)
    if (name == fd_adjoint_types[i].name) return &fd_adjoint_types[i];
  for (const auto& [path, p] : adjoint_plugins())
    for (int i = 0; i < p.n; ++i)
      if (name == p.types[i].name) return &p.types[i];
  return nullptr;
}

// <dir>/<model>_plugin.<ext> -> <dir>/<model>_adjoint.<ext> (fdgen.adjoint.adjoint_plugin_name)
std::string adjoint_plugin_path(const std::string& plugin) {
  const auto pos = plugin.rfind("_plugin");
  if (pos == std::string::npos) return "";
  return plugin.substr(0, pos) + "_adjoint" + plugin.substr(pos + 7);
}

fd_function convert(const fd_adjoint_function& f) {
  return {f.name, f.eval, f.work, f.n_in, f.n_out, f.sparsity_in, f.sparsity_out, f.name_out};
}

// Output order of the adjoint functions (fdgen.adjoint.adjoint_functions).
enum { RES_Q, RES_QD, RES_QDD, RES_LAM, RES_P, RES_T };
enum { IC_Q, IC_QD, IC_P, IC_T };
enum { UPD_Q, UPD_INCR };
enum { OUT_Q, OUT_QD, OUT_QDD, OUT_P, OUT_T };

}  // namespace

void load_adjoint_plugin(const std::string& path) {
  if (adjoint_plugins().count(path)) return;
  std::string err;
  void* h = open_library(path, err);
  if (!h) throw std::runtime_error("cannot load the adjoint plugin " + path + ": " + err);
  auto abi = reinterpret_cast<const char* (*)()>(symbol(h, "fd_adjoint_plugin_abi"));
  auto types = static_cast<const fd_adjoint_type*>(symbol(h, "fd_adjoint_plugin_types"));
  auto n = static_cast<const int*>(symbol(h, "fd_adjoint_plugin_n_types"));
  if (!abi || !types || !n) throw std::runtime_error(path + " is not a freedyn2 adjoint plugin");
  if (std::string(abi()) != FD_ADJOINT_ABI)
    throw std::runtime_error(path + ": generated for adjoint layout '" + abi() + "', this runtime has '" +
                             FD_ADJOINT_ABI + "'; build the adjoint plugin again");
  adjoint_plugins()[path] = {types, *n};
}

// --- recording --------------------------------------------------------------------------------

void Trajectory::attach(System& sys, HhtIntegrator& hht) {
  sys_ = &sys;
  hht_ = &hht;
  post_elems_.clear();
  for (size_t k = 0; k < sys.elems_.size(); ++k)
    if (sys.elems_[k].post) post_elems_.push_back(static_cast<int>(k));
  states_.clear();
  hht.set_accept_hook([this] { record(); });
}

void Trajectory::record() {
  System& sys = *sys_;
  RecordedState s;
  s.t = sys.t;
  s.q = sys.q, s.qd = sys.qd, s.qdd = sys.qdd, s.lam = sys.lam, s.incr = sys.incr;
  s.a = hht_->pseudo_acceleration();
  for (int i = 0; i < sys.n_inputs(); ++i) s.inputs.push_back(sys.input(i));
  for (int k : post_elems_) {
    const std::vector<double>& p = sys.elems_[k].spec.p;
    s.state_p.insert(s.state_p.end(), p.begin(), p.end());
  }
  s.inactive = sys.inactive_constraints();
  states_.push_back(std::move(s));
}

double CostTerm::reference(double time) const {
  if (t.empty()) return target;
  const size_t hi = std::upper_bound(t.begin(), t.end(), time) - t.begin();
  if (hi == 0) return value.front();
  if (hi == t.size()) return value.back();
  const double w = (time - t[hi - 1]) / (t[hi] - t[hi - 1]);
  return value[hi - 1] + w * (value[hi] - value[hi - 1]);
}

double CostTerm::phi(double y, double time, double& dphi) const {
  if (kind != penalty) {
    const double d = y - reference(time);
    dphi = weight * d;
    return 0.5 * weight * d * d;
  }
  const double d = y > upper ? y - upper : y < lower ? y - lower : 0.0;  // signed distance outside
  const double a = std::abs(d), sign = d > 0 ? 1.0 : -1.0;
  if (a == 0.0) {
    dphi = 0.0;
    return 0.0;
  }
  if (linear > 0.0 && a > linear) {
    dphi = weight * sign * linear;
    return weight * (0.5 * linear * linear + linear * (a - linear));
  }
  dphi = weight * d;
  return 0.5 * weight * d * d;
}

// --- the adjoint ------------------------------------------------------------------------------

Adjoint::Adjoint(System& sys, const HhtIntegrator& hht, const Model& model, const std::string& linear_solver)
    : sys_(sys), hht_(hht), ls_name_(linear_solver) {
  if (!hht.scheme().arnold_bruls)
    throw std::runtime_error("adjoint: needs the arnold_bruls form of HHT (solver hht_form), not negrut");
  for (const std::string& plugin : model.plugins) {
    const std::string path = adjoint_plugin_path(plugin);
    if (!path.empty() && std::ifstream(path).good()) load_adjoint_plugin(path);
  }
  elems_.resize(sys.elems_.size());
  int offset = 0;
  for (size_t k = 0; k < sys.elems_.size(); ++k) {
    const System::Instance& e = sys.elems_[k];
    const ElementSpec& s = e.spec;
    Elem& a = elems_[k];
    if (s.newmark != "standard" || s.jacobian != "full")
      throw std::runtime_error("adjoint: element " + s.name + " uses the legacy modified Newmark formulas or an "
                               "iteration matrix without the derivatives of h (legacy profile)");
    const fd_adjoint_type* t = find_adjoint_type(s.type);
    if (!t)
      throw std::runtime_error("adjoint: element type " + s.type + " (element " + s.name + ") has no adjoint functions" +
                               (model.plugins.empty() ? "" : "; build the model's adjoint plugin (fdgen.adjoint)"));
    auto make = [&](const fd_adjoint_function& f, const char* role, bool required) -> std::unique_ptr<GenFunction> {
      if (!f.eval) {
        if (required) throw std::runtime_error("adjoint: element type " + s.type + " has no " + role + " function");
        return nullptr;
      }
      functions_.push_back(convert(f));
      return std::make_unique<GenFunction>(functions_.back());
    };
    a.res = make(t->adj_res, "adj_res", true);
    a.ic = make(t->adj_ic, "adj_ic", true);
    a.update = make(t->adj_update, "adj_update", e.owner());
    a.out = make(t->adj_out, "adj_out", static_cast<bool>(e.out));
    a.mu.resize(e.nv + e.nc);
    a.nu.resize(e.nv + e.nc);
    a.w.resize(e.nq);
    // slots of p the runtime sets: inputs, the road plane, spline segments, element state
    a.free.assign(s.p.size(), 1);
    for (const auto& [index, off] : s.inputs) a.free[off] = 0;
    if (s.road >= 0)
      for (int j = 0; j < 6; ++j) a.free[s.road + j] = 0;
    for (const auto& c : s.splines)
      for (int j = 0; j < 5; ++j) a.free[c.segment + j] = 0;
    if (e.post)
      for (int r : e.post->sparsity_out(0).row) a.free[r] = 0;
    a.out_offset = offset;
    if (e.out) {
      for (int i = 0; i < e.out->n_out(); ++i) {
        if (e.out->sparsity_out(i).ncol != 1) throw std::runtime_error("adjoint: output of " + s.name + " not a vector");
        a.n_out += e.out->sparsity_out(i).nrow;
      }
    } else {
      a.n_out = e.nc;
    }
    a.out_w.resize(a.n_out);
    offset += a.n_out;
  }
  if (offset != static_cast<int>(sys.output_names().size()))
    throw std::runtime_error("adjoint: output channels do not match the elements");
}

void Adjoint::eval_dense(GenFunction& f, const std::vector<const double*>& in, std::vector<std::vector<double>>& buf,
                         const std::vector<double*>& out) {
  buf.resize(f.n_out());
  std::vector<double*> res(f.n_out(), nullptr);
  for (int i = 0; i < f.n_out(); ++i) {
    buf[i].resize(f.sparsity_out(i).nnz());
    if (i < static_cast<int>(out.size()) && out[i]) res[i] = buf[i].data();
  }
  f.eval(in.data(), res.data());
  for (int i = 0; i < f.n_out() && i < static_cast<int>(out.size()); ++i) {
    if (!out[i]) continue;
    const Sparsity& sp = f.sparsity_out(i);
    std::fill(out[i], out[i] + sp.nrow * sp.ncol, 0.0);
    for (int j = 0; j < sp.ncol; ++j)
      for (int k = sp.colind[j]; k < sp.colind[j + 1]; ++k) out[i][j * sp.nrow + sp.row[k]] = buf[i][k];
  }
}

void Adjoint::restore(const RecordedState& s, const RecordedState& p_from) {
  System& sys = sys_;
  sys.q = s.q, sys.qd = s.qd, sys.qdd = s.qdd, sys.lam = s.lam, sys.incr = s.incr;
  sys.t = s.t;
  if (sys.inactive_constraints() != s.inactive) {
    std::vector<int> on;
    for (int c : sys.inactive_constraints())
      if (std::find(s.inactive.begin(), s.inactive.end(), c) == s.inactive.end()) on.push_back(c);
    sys.activate_constraints(on);
    sys.deactivate_constraints(s.inactive);
  }
  size_t pos = 0;
  for (size_t k = 0; k < sys.elems_.size(); ++k) {
    if (!sys.elems_[k].post) continue;
    std::vector<double>& p = sys.elems_[k].spec.p;
    std::copy(p_from.state_p.begin() + pos, p_from.state_p.begin() + pos + p.size(), p.begin());
    pos += p.size();
  }
  for (int i = 0; i < sys.n_inputs(); ++i) sys.set_input(i, s.inputs[i]);
  sys.update_roads();
  sys.update_splines();
}

void Adjoint::out_vjp(const std::vector<double>& w, std::vector<double>& gq, std::vector<double>& gv,
                      std::vector<double>& gqdd, std::vector<double>& glam, std::vector<std::vector<double>>& gp) {
  System& sys = sys_;
  std::vector<double> qb, vb, ab, pb;
  for (size_t k = 0; k < sys.elems_.size(); ++k) {
    System::Instance& e = sys.elems_[k];
    Elem& a = elems_[k];
    bool any = false;
    for (int i = 0; i < a.n_out; ++i) {
      a.out_w[i] = w[a.out_offset + i];
      any = any || a.out_w[i] != 0.0;
    }
    if (!any) continue;
    sys.gather(e);
    if (!a.out) {  // channels are the multipliers
      for (int i = 0; i < e.nc; ++i) glam[e.map[e.nv + i] - sys.nv()] += a.out_w[i];
      continue;
    }
    qb.resize(e.nq), vb.resize(e.nv), ab.resize(e.nv), pb.resize(e.spec.p.size());
    eval_dense(*a.out, {e.q.data(), e.qd.data(), e.qdd.data(), e.spec.p.data(), &sys.t, a.out_w.data()}, a.buf,
               {qb.data(), vb.data(), ab.data(), pb.data()});
    for (int i = 0; i < e.nq; ++i) gq[e.coords[i]] += qb[i];
    for (int i = 0; i < e.nv; ++i) gv[e.map[i]] += vb[i], gqdd[e.map[i]] += ab[i];
    for (size_t j = 0; j < pb.size(); ++j) gp[k][j] += pb[j];
  }
}

void Adjoint::res_vjp(const HhtCoef& c, const std::vector<double>& mu, std::vector<double>& gq,
                      std::vector<double>& gv, std::vector<std::vector<double>>& gp) {
  System& sys = sys_;
  const double coef[] = {c.alpha, c.beta, c.gamma, c.h};
  std::vector<double> qb, vb, pb;
  for (size_t k = 0; k < sys.elems_.size(); ++k) {
    System::Instance& e = sys.elems_[k];
    Elem& a = elems_[k];
    bool any = false;
    for (int i = 0; i < e.nv + e.nc; ++i) {
      const int g = e.map[i];
      // an inactive constraint's row is lam_c = 0, not the element's equation
      a.mu[i] = g >= sys.nv() && !sys.constraint_active(g - sys.nv()) ? 0.0 : mu[g];
      any = any || a.mu[i] != 0.0;
    }
    if (!any) continue;
    sys.gather(e);
    qb.resize(e.nq), vb.resize(e.nv), pb.resize(e.spec.p.size());
    eval_dense(*a.res,
               {e.q.data(), e.qd.data(), e.qdd.data(), e.lam.data(), e.spec.p.data(), coef, e.incr.data(), &sys.t,
                a.mu.data()},
               a.buf, {qb.data(), vb.data(), nullptr, nullptr, pb.data()});
    for (int i = 0; i < e.nq; ++i) gq[e.coords[i]] += qb[i];
    for (int i = 0; i < e.nv; ++i) gv[e.map[i]] += vb[i];
    for (size_t j = 0; j < pb.size(); ++j) gp[k][j] += pb[j];
  }
}

void Adjoint::ic_vjp(const std::vector<double>& nu, std::vector<double>& gq, std::vector<double>& gv,
                     std::vector<std::vector<double>>& gp) {
  System& sys = sys_;
  std::vector<double> qb, vb, pb;
  for (size_t k = 0; k < sys.elems_.size(); ++k) {
    System::Instance& e = sys.elems_[k];
    Elem& a = elems_[k];
    bool any = false;
    for (int i = 0; i < e.nv + e.nc; ++i) {
      const int g = e.map[i];
      a.nu[i] = g >= sys.nv() && !sys.constraint_active(g - sys.nv()) ? 0.0 : nu[g];
      any = any || a.nu[i] != 0.0;
    }
    if (!any) continue;
    sys.gather(e);
    qb.resize(e.nq), vb.resize(e.nv), pb.resize(e.spec.p.size());
    eval_dense(*a.ic,
               {e.q.data(), e.qd.data(), e.qdd.data(), e.lam.data(), e.spec.p.data(), nullptr, nullptr, &sys.t,
                a.nu.data()},
               a.buf, {qb.data(), vb.data(), pb.data()});
    for (int i = 0; i < e.nq; ++i) gq[e.coords[i]] += qb[i];
    for (int i = 0; i < e.nv; ++i) gv[e.map[i]] += vb[i];
    for (size_t j = 0; j < pb.size(); ++j) gp[k][j] += pb[j];
  }
}

void Adjoint::update_vjp(const std::vector<double>& q_n, const std::vector<double>& incr, const std::vector<double>& w,
                         std::vector<double>& uq, std::vector<double>& uincr) {
  System& sys = sys_;
  uq.assign(sys.nq(), 0.0);
  uincr.assign(sys.nv(), 0.0);
  std::vector<double> qb, ib;
  for (size_t k = 0; k < sys.elems_.size(); ++k) {
    System::Instance& e = sys.elems_[k];
    if (!e.owner()) continue;
    Elem& a = elems_[k];
    for (int i = 0; i < e.nq; ++i) e.q_n[i] = q_n[e.coords[i]], a.w[i] = w[e.coords[i]];
    for (int i = 0; i < e.nv; ++i) e.incr[i] = incr[e.map[i]];
    qb.resize(e.nq), ib.resize(e.nv);
    eval_dense(*a.update, {e.q_n.data(), e.incr.data(), a.w.data()}, a.buf, {qb.data(), ib.data()});
    for (int i = 0; i < e.nq; ++i) uq[e.coords[i]] = qb[i];
    for (int i = 0; i < e.nv; ++i) uincr[e.map[i]] = ib[i];
  }
}

void Adjoint::solve_transposed(const CsrMatrix& A, const std::vector<double>& b, std::vector<double>& x) {
  const int n = A.n;
  At_.n = n;
  At_.rowptr.assign(n + 1, 0);
  for (int k = 0; k < A.nnz(); ++k) ++At_.rowptr[A.col[k] + 1];
  for (int i = 0; i < n; ++i) At_.rowptr[i + 1] += At_.rowptr[i];
  At_.col.resize(A.nnz());
  At_.val.resize(A.nnz());
  std::vector<int> next(At_.rowptr.begin(), At_.rowptr.end() - 1);
  for (int i = 0; i < n; ++i)  // rows of A in order: the columns of each row of A^T come sorted
    for (int k = A.rowptr[i]; k < A.rowptr[i + 1]; ++k) {
      const int p = next[A.col[k]]++;
      At_.col[p] = i;
      At_.val[p] = A.val[k];
    }
  std::vector<int> pattern = At_.rowptr;
  pattern.insert(pattern.end(), At_.col.begin(), At_.col.end());
  if (!ls_ || pattern != pattern_) {  // a new pattern (constraints switched): a new analysis
    ls_ = make_linear_solver(ls_name_);
    pattern_ = std::move(pattern);
  }
  ls_->factorize(At_);
  x.resize(n);
  ls_->solve(b.data(), x.data());
}

Gradient Adjoint::gradient(const Trajectory& traj, const Cost& cost) {
  System& sys = sys_;
  const std::vector<RecordedState>& S = traj.states();
  if (S.empty()) throw std::runtime_error("adjoint: no recorded states (Trajectory::attach before initialize)");
  const int nq = sys.nq(), nv = sys.nv(), nc = sys.nc(), nx = sys.nx(), N = static_cast<int>(S.size()) - 1;
  const int n_out = static_cast<int>(sys.output_names().size());
  const HhtIntegrator::Scheme sc = hht_.scheme();
  const double beta = sc.beta, gamma = sc.gamma;
  for (const CostTerm& term : cost.terms)
    if (term.channel < 0 || term.channel >= n_out) throw std::runtime_error("adjoint: cost term of an unknown channel");
  if (cost.end_channel >= n_out) throw std::runtime_error("adjoint: end condition of an unknown channel");

  Gradient G;
  G.p.resize(elems_.size());
  G.p_free.resize(elems_.size());
  std::vector<std::vector<double>> gp(elems_.size());
  for (size_t k = 0; k < elems_.size(); ++k) {
    G.p[k].assign(sys.elems_[k].spec.p.size(), 0.0);
    G.p_free[k] = elems_[k].free;
    gp[k].assign(G.p[k].size(), 0.0);
  }
  G.inputs.assign(N + 1, std::vector<double>(sys.n_inputs(), 0.0));
  for (const RecordedState& s : S) G.t.push_back(s.t);

  // The channels of the cost at every state (a pass forward over the recorded states).
  std::vector<int> used;  // channels, each once
  auto use = [&](int c) {
    if (c >= 0 && std::find(used.begin(), used.end(), c) == used.end()) used.push_back(c);
  };
  for (const CostTerm& term : cost.terms) use(term.channel);
  use(cost.end_channel);
  auto col = [&](int c) { return static_cast<int>(std::find(used.begin(), used.end(), c) - used.begin()); };
  std::vector<double> y;
  std::vector<std::vector<double>> Y(N + 1, std::vector<double>(used.size()));
  for (int n = 0; n <= N; ++n) {
    restore(S[n], S[n]);
    sys.outputs(y);
    for (size_t j = 0; j < used.size(); ++j) Y[n][j] = y[used[j]];
  }
  // The end: the run's end, or the first crossing of the end condition between states e-1 and e
  // at t_end = t_e-1 + theta h (linear in the condition between them).
  int e = N;
  double theta = 1.0, dtheta_a = 0.0, dtheta_b = 0.0;  // d theta / d g_e-1, d theta / d g_e
  if (cost.end_channel >= 0) {
    const int j = col(cost.end_channel);
    const double g0 = Y[0][j] - cost.end_value;
    if (g0 == 0.0) throw std::runtime_error("adjoint: the end condition holds at the start");
    e = -1;
    for (int n = 1; n <= N && e < 0; ++n)
      if ((Y[n][j] - cost.end_value) * g0 <= 0.0) e = n;
    if (e < 0)
      throw std::runtime_error("adjoint: the end condition (" + sys.output_names()[cost.end_channel] +
                               " = " + std::to_string(cost.end_value) + ") is not reached in the run");
    const double ga = Y[e - 1][j] - cost.end_value, gb = Y[e][j] - cost.end_value;
    theta = ga / (ga - gb);
    dtheta_a = -gb / ((ga - gb) * (ga - gb));
    dtheta_b = ga / ((ga - gb) * (ga - gb));
  }
  G.end_state = e;
  const double h_end = e > 0 ? S[e].t - S[e - 1].t : 0.0;
  G.end_time = e > 0 ? S[e - 1].t + theta * h_end : S[0].t;
  // Quadrature weights on [0, t_end]: trapezoidal up to t_e-1, then the part theta of the last
  // interval with the integrand linear in it: theta h ((2 - theta) phi_e-1 + theta phi_e) / 2.
  std::vector<double> eta(N + 1, 0.0);
  for (int n = 0; n < e - 1; ++n) {
    const double h = S[n + 1].t - S[n].t;
    eta[n] += 0.5 * h, eta[n + 1] += 0.5 * h;
  }
  if (e > 0) eta[e - 1] += 0.5 * theta * h_end * (2.0 - theta), eta[e] += 0.5 * theta * theta * h_end;
  // Cost and its cotangents C[n][j] with respect to the channels at every state.
  std::vector<std::vector<double>> C(N + 1, std::vector<double>(used.size(), 0.0));
  std::vector<double> phi_n(N + 1, 0.0);  // the integrand at each state
  double dJ_dtheta = 0.0, dphi;
  for (const CostTerm& term : cost.terms) {
    const int j = col(term.channel);
    if (term.kind == CostTerm::final) {  // at t_end, the channel interpolated as the end time is
      const double ye = e > 0 ? (1.0 - theta) * Y[e - 1][j] + theta * Y[e][j] : Y[0][j];
      G.cost += term.phi(ye, G.end_time, dphi);
      if (e > 0) {
        C[e - 1][j] += (1.0 - theta) * dphi, C[e][j] += theta * dphi;
        dJ_dtheta += dphi * (Y[e][j] - Y[e - 1][j]);
      } else {
        C[0][j] += dphi;
      }
      continue;
    }
    for (int n = 0; n <= e; ++n) {
      const double v = term.phi(Y[n][j], S[n].t, dphi);
      phi_n[n] += v;
      G.cost += eta[n] * v;
      C[n][j] += eta[n] * dphi;
    }
  }
  G.cost += cost.time_weight * G.end_time;
  if (cost.end_channel >= 0 && e > 0) {
    // d J / d t_end = time weight + integrand at t_end; t_end = t_e-1 + theta h
    dJ_dtheta += h_end * (cost.time_weight + (1.0 - theta) * phi_n[e - 1] + theta * phi_n[e]);
    const int j = col(cost.end_channel);
    C[e - 1][j] += dJ_dtheta * dtheta_a;
    C[e][j] += dJ_dtheta * dtheta_b;
  }

  std::vector<double> gq(nq, 0.0), gv(nv, 0.0), gqdd(nv, 0.0), ga(nv, 0.0), glam(nc, 0.0);
  std::vector<double> wy, gx(nx), mu, nu, uq, uincr, eq, ev, ea(nv);
  // gp holds the parameter cotangents of one state: into G (parameters, inputs at that state)
  auto collect = [&](int n) {
    for (size_t k = 0; k < elems_.size(); ++k)
      for (size_t j = 0; j < gp[k].size(); ++j) {
        if (elems_[k].free[j]) G.p[k][j] += gp[k][j];
      }
    for (int i = 0; i < sys.n_inputs(); ++i)
      for (const System::InputSlot& slot : sys.input_slots_[i]) G.inputs[n][i] += gp[slot.elem][slot.p];
    for (auto& v : gp) std::fill(v.begin(), v.end(), 0.0);
  };
  // the cotangents of the cost at state n (System restored there)
  auto cost_at = [&](int n) {
    wy.assign(n_out, 0.0);
    bool any = false;
    for (size_t j = 0; j < used.size(); ++j) {
      wy[used[j]] += C[n][j];
      any = any || C[n][j] != 0.0;
    }
    if (any) out_vjp(wy, gq, gv, gqdd, glam, gp);
  };

  // states after the end do not enter the cost: the sweep starts at the end state
  for (int n = e; n >= 1; --n) {
    const RecordedState &s = S[n], &s0 = S[n - 1];
    restore(s, s);
    cost_at(n);
    // the step from n-1 to n, evaluated with the element state of n-1
    if (!traj.post_elems_.empty()) restore(s, s0);
    const double h = s.t - s0.t;
    const HhtCoef coef{0.0, sc.c1 * beta, sc.c1 * gamma, h};
    update_vjp(s0.q, s.incr, gq, uq, uincr);
    for (int i = 0; i < nv; ++i) {
      const double g_a = ga[i] + h * h * beta * uincr[i] + h * gamma * gv[i];
      gx[i] = -(gqdd[i] + sc.c1 * g_a);
    }
    for (int c = 0; c < nc; ++c) gx[nv + c] = -glam[c];
    solve_transposed(sys.iteration_matrix(coef), gx, mu);
    eq = gq, ev = gv;
    res_vjp(coef, mu, eq, ev, gp);
    update_vjp(s0.q, s.incr, eq, uq, uincr);
    for (int i = 0; i < nv; ++i) {
      ea[i] = ga[i] + h * h * beta * uincr[i] + h * gamma * ev[i];
      gv[i] = ev[i] + h * uincr[i];
      ga[i] = h * h * (0.5 - beta) * uincr[i] + h * (1.0 - gamma) * ev[i] + sc.c3 * ea[i];
      gqdd[i] = sc.c2 * ea[i];
    }
    gq = uq;
    std::fill(glam.begin(), glam.end(), 0.0);
    collect(n);
  }
  // the initial state: consistent accelerations A [qdd_0; lam_0] = b, a_0 = qdd_0
  restore(S[0], S[0]);
  cost_at(0);
  std::vector<double> b(nx), phi(nx), phid(nx);
  const CsrMatrix& A = sys.ic_system(b.data(), phi.data(), phid.data());
  for (int i = 0; i < nv; ++i) gx[i] = -(gqdd[i] + ga[i]);
  for (int c = 0; c < nc; ++c) gx[nv + c] = -glam[c];
  solve_transposed(A, gx, nu);
  ic_vjp(nu, gq, gv, gp);
  collect(0);
  G.q0 = gq;
  G.qd0 = gv;
  return G;
}

}  // namespace fd
