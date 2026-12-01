// freedyn2_adjoint: simulate a generated model and compute the gradient of a cost functional
// with the discrete adjoint method (freedyn2/adjoint.hpp). A program of its own: freedyn2_run
// knows nothing of it.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "freedyn2/adjoint.hpp"
#include "freedyn2/hht.hpp"
#include "freedyn2/linear_solver.hpp"
#include "freedyn2/model.hpp"
#include "freedyn2/system.hpp"

namespace {

void usage() {
  std::cerr << "usage: freedyn2_adjoint model.fdm --cost COST [-o gradient.json] [--result result.csv]\n"
               "                    [--end-time T] [--step H] [--fixed-step] [--adaptive pi|legacy] [--tolerance E]\n"
               "                    [--rho-inf R] [--alpha A] [--linear-solver klu|sparselu|dense]\n"
               "                    [--input NAME=VALUE] [--inputs FILE.csv]\n"
               "COST: one term per line, # comments:\n"
               "  integral CHANNEL WEIGHT [TARGET | FILE.csv:COLUMN]   0.5 WEIGHT integral (y - ref)^2 dt\n"
               "  final CHANNEL WEIGHT [TARGET | FILE.csv:COLUMN]      0.5 WEIGHT (y(t_end) - ref)^2\n"
               "  penalty CHANNEL WEIGHT LOWER UPPER [LINEAR]          WEIGHT integral P(y) dt: 0 in [LOWER, UPPER],\n"
               "                                                       0.5 d^2 outside, linear beyond d = LINEAR\n"
               "  end CHANNEL VALUE                                    t_end: where CHANNEL first crosses VALUE\n"
               "                                                       (default: the end time of the run)\n"
               "  time WEIGHT                                          WEIGHT t_end (time-optimal control)\n"
               "  (a reference FILE.csv has the header t,NAME,...; linear between its rows)\n";
}

std::vector<std::string> split_csv(const std::string& l) {
  std::vector<std::string> cells;
  std::string cell;
  for (char c : l) {
    if (c == ',') cells.push_back(cell), cell.clear();
    else if (c != '\r' && c != ' ') cell += c;
  }
  cells.push_back(cell);
  return cells;
}

// A CSV table with the header t,NAME,...
struct Table {
  std::vector<std::string> names;  // after t
  std::vector<double> t;
  std::vector<std::vector<double>> rows;

  void load(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open " + path);
    std::string line;
    if (!std::getline(in, line)) throw std::runtime_error(path + ": empty");
    const auto header = split_csv(line);
    if (header.empty() || header[0] != "t") throw std::runtime_error(path + ": the first column must be t");
    names.assign(header.begin() + 1, header.end());
    while (std::getline(in, line)) {
      if (line.find_first_not_of(" \r") == std::string::npos) continue;
      const auto cells = split_csv(line);
      if (cells.size() != header.size()) throw std::runtime_error(path + ": row with a wrong number of cells");
      t.push_back(std::stod(cells[0]));
      if (t.size() > 1 && t.back() <= t[t.size() - 2]) throw std::runtime_error(path + ": t must increase");
      std::vector<double> row;
      for (size_t k = 1; k < cells.size(); ++k) row.push_back(std::stod(cells[k]));
      rows.push_back(row);
    }
    if (t.empty()) throw std::runtime_error(path + ": no rows");
  }
  int column(const std::string& name) const {
    const auto it = std::find(names.begin(), names.end(), name);
    return it == names.end() ? -1 : static_cast<int>(it - names.begin());
  }
  // rows hi-1, hi and the weight of hi at time (linear, held outside: one row)
  void weights(double time, size_t& lo, size_t& hi, double& w) const {
    hi = std::upper_bound(t.begin(), t.end(), time) - t.begin();
    if (hi == 0) lo = hi = 0, w = 0.0;
    else if (hi == t.size()) lo = hi = t.size() - 1, w = 0.0;
    else lo = hi - 1, w = (time - t[lo]) / (t[hi] - t[lo]);
  }
  double value(double time, int col) const {
    size_t lo, hi;
    double w;
    weights(time, lo, hi, w);
    return rows[lo][col] + w * (rows[hi][col] - rows[lo][col]);
  }
};

fd::Cost read_cost(const std::string& path, const fd::System& sys) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open " + path);
  std::string dir = path.substr(0, path.find_last_of("/\\") + 1);
  fd::Cost cost;
  auto channel_index = [&](const std::string& channel) {
    const auto& names = sys.output_names();
    const auto it = std::find(names.begin(), names.end(), channel);
    if (it == names.end()) throw std::runtime_error(path + ": the model has no output channel " + channel);
    return static_cast<int>(it - names.begin());
  };
  std::string line;
  while (std::getline(in, line)) {
    line = line.substr(0, line.find('#'));
    std::istringstream ss(line);
    std::string kind, channel, ref;
    if (!(ss >> kind)) continue;
    if (kind == "time") {
      if (!(ss >> cost.time_weight)) throw std::runtime_error(path + ": time WEIGHT expected");
      continue;
    }
    if (kind == "end") {
      if (!(ss >> channel >> cost.end_value)) throw std::runtime_error(path + ": end CHANNEL VALUE expected");
      cost.end_channel = channel_index(channel);
      continue;
    }
    fd::CostTerm term;
    if (kind == "integral") term.kind = fd::CostTerm::integral;
    else if (kind == "final") term.kind = fd::CostTerm::final;
    else if (kind == "penalty") term.kind = fd::CostTerm::penalty;
    else throw std::runtime_error(path + ": a term is integral, final, penalty, end or time, not " + kind);
    if (!(ss >> channel >> term.weight)) throw std::runtime_error(path + ": " + kind + " CHANNEL WEIGHT expected");
    term.channel = channel_index(channel);
    if (term.kind == fd::CostTerm::penalty) {
      if (!(ss >> term.lower >> term.upper)) throw std::runtime_error(path + ": penalty CHANNEL WEIGHT LOWER UPPER expected");
      if (term.lower > term.upper) throw std::runtime_error(path + ": penalty with LOWER above UPPER");
      ss >> term.linear;
    } else if (ss >> ref) {
      const auto colon = ref.rfind(':');
      if (colon != std::string::npos && colon > 1) {  // FILE.csv:COLUMN (not a Windows drive letter)
        std::string file = ref.substr(0, colon);
        if (!(file.size() > 1 && (file[0] == '/' || file[1] == ':'))) file = dir + file;
        Table table;
        table.load(file);
        const int c = table.column(ref.substr(colon + 1));
        if (c < 0) throw std::runtime_error(file + ": no column " + ref.substr(colon + 1));
        term.t = table.t;
        for (const auto& row : table.rows) term.value.push_back(row[c]);
      } else {
        term.target = std::stod(ref);
      }
    }
    cost.terms.push_back(term);
  }
  return cost;
}

std::string num(double v) {
  char buf[32];
  if (!std::isfinite(v)) return "null";
  std::snprintf(buf, sizeof buf, "%.17g", v);
  return buf;
}

std::string json_array(const std::vector<double>& v) {
  std::string s = "[";
  for (size_t i = 0; i < v.size(); ++i) s += (i ? ", " : "") + num(v[i]);
  return s + "]";
}

std::string json_string(const std::string& s) {
  std::string out = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    out += c;
  }
  return out + "\"";
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    usage();
    return 2;
  }
  try {
    fd::Model model = fd::load_model(argv[1]);
    std::string out_path = model.name + "_gradient.json", result_path, cost_path, inputs_path;
    std::string linear_solver = fd::default_linear_solver();
    std::vector<std::pair<std::string, double>> constant_inputs;
    for (int i = 2; i < argc; ++i) {
      auto next = [&]() -> const char* {
        if (i + 1 >= argc) throw std::runtime_error(std::string("missing value for ") + argv[i]);
        return argv[++i];
      };
      if (!std::strcmp(argv[i], "-o")) out_path = next();
      else if (!std::strcmp(argv[i], "--cost")) cost_path = next();
      else if (!std::strcmp(argv[i], "--result")) result_path = next();
      else if (!std::strcmp(argv[i], "--end-time")) model.solver.end_time = std::stod(next());
      else if (!std::strcmp(argv[i], "--step")) model.solver.step = std::stod(next());
      else if (!std::strcmp(argv[i], "--tolerance")) model.solver.eps = std::stod(next());
      else if (!std::strcmp(argv[i], "--alpha")) model.solver.alpha = std::stod(next());
      else if (!std::strcmp(argv[i], "--rho-inf")) model.solver.rho_inf = std::stod(next());
      else if (!std::strcmp(argv[i], "--fixed-step")) model.solver.adaptive = false;
      else if (!std::strcmp(argv[i], "--adaptive")) model.solver.adaptive = true, model.solver.controller = next();
      else if (!std::strcmp(argv[i], "--linear-solver")) linear_solver = next();
      else if (!std::strcmp(argv[i], "--inputs")) inputs_path = next();
      else if (!std::strcmp(argv[i], "--input")) {
        const std::string a = next();
        const auto eq = a.find('=');
        if (eq == std::string::npos) throw std::runtime_error("--input expects NAME=VALUE, got " + a);
        constant_inputs.emplace_back(a.substr(0, eq), std::stod(a.substr(eq + 1)));
      } else {
        usage();
        return 2;
      }
    }
    if (cost_path.empty()) {
      usage();
      return 2;
    }
    const fd::SolverSettings& s = model.solver;
    if (s.statics) throw std::runtime_error("adjoint: the static equilibrium at the start is not differentiated");
    if (s.newton == "fixed") throw std::runtime_error("adjoint: needs converged steps, not newton fixed");
    fd::System sys(model);
    for (const auto& [name, value] : constant_inputs) {
      const int i = sys.input_index(name);
      if (i < 0) throw std::runtime_error("the model has no input '" + name + "'");
      sys.set_input(i, value);
    }
    Table series;
    std::vector<int> series_input;
    if (!inputs_path.empty()) {
      series.load(inputs_path);
      for (const auto& name : series.names) {
        const int i = sys.input_index(name);
        if (i < 0) throw std::runtime_error(inputs_path + ": the model has no input '" + name + "'");
        series_input.push_back(i);
      }
    }
    auto before_step = [&](double t_new) {
      for (size_t k = 0; k < series_input.size(); ++k) sys.set_input(series_input[k], series.value(t_new, static_cast<int>(k)));
    };
    const fd::Cost cost = read_cost(cost_path, sys);

    fd::HhtIntegrator hht(sys, s, linear_solver);
    fd::Trajectory traj;
    traj.attach(sys, hht);
    std::ofstream result;
    std::vector<double> y;
    if (!result_path.empty()) {
      result.open(result_path);
      if (!result) throw std::runtime_error("cannot write " + result_path);
      result << "t";
      for (const auto& n : sys.output_names()) result << ',' << n;
      result << '\n';
    }
    auto write_output = [&](double t) {
      if (!result.is_open()) return;
      sys.outputs(y);
      result << num(t);
      for (double v : y) result << ',' << num(v);
      result << '\n';
    };
    long n_steps = 0;
    if (s.adaptive) {
      fd::LegacyTimeStepper legacy(hht, s);
      fd::PiTimeStepper pi(hht, s);
      n_steps = s.controller == "pi" ? pi.run(write_output, nullptr, before_step)
                                     : legacy.run(write_output, nullptr, before_step);
    } else {
      n_steps = std::lround(s.end_time / s.step);
      const long out_every = std::max(1L, std::lround(s.output_step / s.step));
      before_step(0.0);
      hht.initialize();
      write_output(0.0);
      for (long n = 1; n <= n_steps; ++n) {
        before_step(n * s.step);
        hht.step();
        if (n % out_every == 0 || n == n_steps) write_output(hht.time());
      }
    }

    fd::Adjoint adjoint(sys, hht, model, linear_solver);
    const fd::Gradient g = adjoint.gradient(traj, cost);

    std::ofstream out(out_path);
    if (!out) throw std::runtime_error("cannot write " + out_path);
    out << "{\n  \"cost\": " << num(g.cost) << ",\n  \"end_time\": " << num(g.end_time) << ",\n  \"end_state\": "
        << g.end_state << ",\n  \"states\": " << g.t.size() << ",\n  \"parameters\": [";
    for (size_t k = 0; k < model.elements.size(); ++k) {
      std::vector<double> free(g.p_free[k].begin(), g.p_free[k].end());
      out << (k ? "," : "") << "\n    {\"element\": " << json_string(model.elements[k].name)
          << ", \"type\": " << json_string(model.elements[k].type) << ", \"dJ_dp\": " << json_array(g.p[k])
          << ", \"free\": " << json_array(free) << "}";
    }
    out << "\n  ],\n  \"t\": " << json_array(g.t) << ",\n  \"inputs\": {";
    for (int i = 0; i < sys.n_inputs(); ++i) {
      std::vector<double> col;
      for (const auto& row : g.inputs) col.push_back(row[i]);
      out << (i ? "," : "") << "\n    " << json_string(sys.input_names()[i]) << ": " << json_array(col);
    }
    out << "\n  },\n";
    if (!series_input.empty()) {
      // dJ/d(row values) of the inputs file: the input at a state is linear in two rows
      std::vector<std::vector<double>> d(series.names.size(), std::vector<double>(series.t.size(), 0.0));
      for (size_t n = 0; n < g.t.size(); ++n) {
        size_t lo, hi;
        double w;
        series.weights(g.t[n], lo, hi, w);
        for (size_t k = 0; k < series_input.size(); ++k) {
          const double gi = g.inputs[n][series_input[k]];
          d[k][lo] += (1.0 - w) * gi;
          if (hi != lo) d[k][hi] += w * gi;
        }
      }
      out << "  \"input_series\": {\n    \"t\": " << json_array(series.t);
      for (size_t k = 0; k < series.names.size(); ++k) out << ",\n    " << json_string(series.names[k]) << ": " << json_array(d[k]);
      out << "\n  },\n";
    }
    out << "  \"q0\": " << json_array(g.q0) << ",\n  \"qd0\": " << json_array(g.qd0) << "\n}\n";
    std::printf("model %s: %ld steps, cost %.10g, end time %.10g, gradient: %s\n", model.name.c_str(), n_steps, g.cost,
                g.end_time, out_path.c_str());
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
