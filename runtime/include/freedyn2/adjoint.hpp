#pragma once
// Discrete adjoint method (Lauss, Oberpeilsteiner, Steiner, Nachbagauer: The discrete adjoint
// gradient computation for optimization problems in multibody dynamics): the gradient of a cost
// functional of a simulated motion with respect to the element parameters, the runtime inputs at
// every accepted step and the initial state, exact for the discrete solution of HhtIntegrator
// (Arnold-Bruls HHT or generalized-alpha, any sequence of step sizes).
//
// Kept apart from the forward simulation: a Trajectory records the accepted states through
// HhtIntegrator::set_accept_hook (without it nothing is recorded and nothing is slower), and
// Adjoint evaluates the generated adjoint functions of the element types (fdgen.adjoint, a
// registry of their own, fd_adjoint_registry; for a model plugin <model>_adjoint.so next to
// <model>_plugin.so). It reads the System's elements (a friend) and uses its iteration and
// initial-condition matrices; it changes nothing of the forward code path.
//
// The backward sweep, per accepted step n (state s_n = (q, qd, qdd, a, lam), unknowns x = [qdd;
// lam] of the step, a_n+1 = c1 qdd_n+1 + c2 qdd_n + c3 a_n, incr = h qd_n + h^2 ((1/2 - beta) a_n
// + beta a_n+1), qd_n+1 = qd_n + h ((1 - gamma) a_n + gamma a_n+1), q_n+1 = update(q_n, incr),
// residual R(q_n+1, qd_n+1, x) = 0): with g the cotangent of s_n+1 (cost and later steps),
//   J^T mu = -(d s_n+1 / dx)^T g                      J: the iteration matrix of the step
//   e = g + (dR/d(q, qd))^T mu                        the cotangent of q_n+1, qd_n+1 incl. R
//   g(s_n) = (d s_n+1 / d s_n)^T e (Newmark, update)  dJ/dp += (dR/dp)^T mu
// and at the initial state A^T nu = -g(qdd_0, lam_0) with the initial-condition matrix A.
// Derivatives in the stored coordinates (fdgen.adjoint): the chain through the elements' update
// functions is exact on the Lie group. Not differentiated (held as computed): the step sizes
// (also those ended at an event), the assembly of the initial positions and the projection of
// the initial velocities (exact for a consistent initial state), switches of redundant
// constraints, the element state of post functions (continuous angles), the spline segments.

#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "freedyn2/hht.hpp"
#include "freedyn2/linear_solver.hpp"
#include "freedyn2/model.hpp"
#include "freedyn2/system.hpp"

namespace fd {

// One accepted state of the integration (index 0: the consistent initial state).
struct RecordedState {
  double t = 0.0;
  std::vector<double> q, qd, qdd, lam, a, incr;  // incr: of the step that ended here
  std::vector<double> inputs;                     // runtime input values used in that step
  std::vector<double> state_p;                    // parameters of the elements with post functions
  std::vector<int> inactive;                      // constraints switched off in that step
};

// The accepted states of a run (HhtIntegrator::set_accept_hook).
class Trajectory {
 public:
  // Record the states of this integrator from now on (call before HhtIntegrator::initialize).
  void attach(System& sys, HhtIntegrator& hht);
  const std::vector<RecordedState>& states() const { return states_; }
  void clear() { states_.clear(); }

 private:
  void record();
  System* sys_ = nullptr;
  HhtIntegrator* hht_ = nullptr;
  std::vector<int> post_elems_;
  std::vector<RecordedState> states_;
  friend class Adjoint;
};

// A term of the cost, of one output channel y:
//   integral  0.5 weight integral (y - ref)^2 dt  (trapezoidal rule on the accepted states)
//   final     0.5 weight (y - ref)^2 at the end
//   penalty   weight integral P(y) dt, P = 0 inside [lower, upper], 0.5 d^2 at a distance d
//             outside up to `linear`, then linear with the slope there (once continuously
//             differentiable: Eichmair et al., time-optimal control, Eq. 32)
// ref: linear in time between the points (t, value), held outside; no points: the constant target.
struct CostTerm {
  enum Kind { integral, final, penalty };
  Kind kind = integral;
  int channel = -1;  // System::output_names index
  double weight = 1.0;
  std::vector<double> t, value;
  double target = 0.0;
  double lower = 0.0, upper = 0.0, linear = 0.0;  // penalty; linear <= 0: quadratic only
  double reference(double time) const;
  // The term's integrand (integral, penalty) or value (final) at y, and its derivative dphi/dy.
  double phi(double y, double time, double& dphi) const;
};

// The cost: its terms, the time (time_weight t_end) and the end: without end_channel the end
// time of the run; with it the first time the channel crosses end_value (interpolated linearly
// between the two accepted states around the crossing), a free end time (time-optimal control,
// Eichmair, Lauss, Oberpeilsteiner, Nachbagauer, Steiner: the end at the finish line). Integral
// terms run to that time, final terms are taken there; the gradient includes the change of the
// end time with the states.
struct Cost {
  std::vector<CostTerm> terms;
  int end_channel = -1;
  double end_value = 0.0;
  double time_weight = 0.0;
};

struct Gradient {
  double cost = 0.0;
  double end_time = 0.0;                    // t_end of the cost
  int end_state = 0;                        // the first recorded state at or past it
  std::vector<double> t;                    // times of the recorded states
  std::vector<std::vector<double>> p;       // dJ/dp per element (Model::elements order)
  std::vector<std::vector<char>> p_free;    // per slot: a parameter (0: set by the runtime)
  std::vector<std::vector<double>> inputs;  // dJ/du_i at each state (rows: states, columns: inputs)
  std::vector<double> q0, qd0;              // dJ/dq(0), dJ/dqd(0) (stored coordinates, velocity dofs)
};

class Adjoint {
 public:
  // Throws if an element type has no adjoint functions or the settings are not supported (the
  // Negrut form, legacy modified Newmark formulas, iteration matrices without the derivatives of
  // h: their Jacobians are not those of the residual).
  Adjoint(System& sys, const HhtIntegrator& hht, const Model& model, const std::string& linear_solver);
  // The cost of the recorded run and its gradient. Leaves the System at the initial state.
  // Throws if the end channel does not cross end_value in the run.
  Gradient gradient(const Trajectory& traj, const Cost& cost);

 private:
  struct Elem {
    std::unique_ptr<GenFunction> res, ic, update, out;
    std::vector<double> mu, nu, w, out_w;
    std::vector<std::vector<double>> buf;
    std::vector<char> free;  // p slots that are parameters
    int n_out = 0;           // channels of this element
    int out_offset = 0;      // its first channel in System::outputs
  };
  void restore(const RecordedState& s, const RecordedState& p_from);
  // (d out/d .)^T w for channel cotangents w (all channels): adds to the cotangents.
  void out_vjp(const std::vector<double>& w, std::vector<double>& gq, std::vector<double>& gv,
               std::vector<double>& gqdd, std::vector<double>& glam, std::vector<std::vector<double>>& gp);
  void res_vjp(const HhtCoef& c, const std::vector<double>& mu, std::vector<double>& gq, std::vector<double>& gv,
               std::vector<std::vector<double>>& gp);
  void ic_vjp(const std::vector<double>& nu, std::vector<double>& gq, std::vector<double>& gv,
              std::vector<std::vector<double>>& gp);
  // (d update/d q_n)^T w, (d update/d incr)^T w of the owners at (q_n, incr).
  void update_vjp(const std::vector<double>& q_n, const std::vector<double>& incr, const std::vector<double>& w,
                  std::vector<double>& uq, std::vector<double>& uincr);
  // x = A^-T b (its own solver: the transposed pattern).
  void solve_transposed(const CsrMatrix& A, const std::vector<double>& b, std::vector<double>& x);
  // Evaluate f with inputs in, outputs scattered dense into out (nullptr: skipped).
  void eval_dense(GenFunction& f, const std::vector<const double*>& in, std::vector<std::vector<double>>& buf,
                  const std::vector<double*>& out);

  System& sys_;
  const HhtIntegrator& hht_;
  std::string ls_name_;
  std::deque<fd_function> functions_;  // tables of the adjoint functions (GenFunction keeps a pointer)
  std::vector<Elem> elems_;
  std::unique_ptr<LinearSolver> ls_;
  CsrMatrix At_;
  std::vector<int> pattern_;  // column indices of the factorized transposed matrix
};

// Load <model>_adjoint.so for a model plugin (fdgen.adjoint.generate_adjoint_plugin); the runtime
// looks for it next to each plugin of the model when an element type is not built in.
void load_adjoint_plugin(const std::string& path);

}  // namespace fd
