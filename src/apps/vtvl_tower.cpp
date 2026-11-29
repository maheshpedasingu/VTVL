// vtvl_tower.cpp - DC-1: the catch tower from the command line (JSON out). The Python side reads the
// TOML files (config/tower/) and passes every value; nothing is hidden in defaults it does not see.
//
//   vtvl_tower run  [--set NAME VALUE ...] --state 19 numbers --cmd TH0 TH1 [--thrust FX FY FZ]
//                   --dt DT --duration T [--csv FILE]
//   vtvl_tower gap  [--set NAME VALUE ...] --clearance M
//   vtvl_tower capture [--set NAME VALUE ...] --state 19 numbers --dt DT --duration T [--csv FILE]
//                   (DC-1 increment 2: sensing, approach guidance and arm timing; the arms start at arms.open_deg)
//
// NAME: tower.carriage_height, tower.catch_x, tower.gravity; contact.{stiffness,damping,ramp,friction,
// friction_velocity}; arm.{pivot_x,pivot_y,length,radius,angle_min_deg,angle_max_deg,rate_deg_s,tau_s,mass,
// spring,damper,stroke,bump_factor,rated_load} (both arms) or arm0.* / arm1.* (one arm); vehicle.{mass,length,
// diameter,x_cg,i_axial,i_trans}; hp0.* / hp1.* {station,azimuth_deg,protrusion,radius}.
// capture only: approach.{max_thrust,throttle_min,throttle_max,thrust_tau,torque_max,att_wn,att_zeta,guidance_hz,
// lat_wn,lat_zeta,a_lat_max,v_lat_max,h_clear,clear_corridor,h_tau,corridor_v,k_v,h_align,v_descent,v_max,a_brake,corridor,corridor_x,tilt_max_deg,abort_height,abort_lateral,
// abort_lateral_x,
// abort_tilt_deg,support_fraction,support_s}; sensing.{rate_hz,pos_sigma,vel_sigma,bias_x,bias_y,bias_z,att_sigma_deg,
// rate_sigma_deg_s,filter_tau,seed}; arms.{open_deg,lead_s,clearance,delay0,delay1,enabled0,enabled1}.
// State: x y z vx vy vz qw qx qy qz wx wy wz th0 z0 zd0 th1 z1 zd1 (T frame; q body->T; angles rad).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "tower/capture.hpp"
#include "tower/tower.hpp"

namespace {

using namespace vtvl::tower;

double num(const std::string& s) {
    char* end = nullptr;
    const double v = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0' || !std::isfinite(v)) throw std::invalid_argument("not a number: " + s);
    return v;
}

void set_arm(Arm& a, const std::string& k, double v) {
    if (k == "pivot_x") a.pivot_x = v;
    else if (k == "pivot_y") a.pivot_y = v;
    else if (k == "length") a.length = v;
    else if (k == "radius") a.radius = v;
    else if (k == "angle_min_deg") a.angle_min_deg = v;
    else if (k == "angle_max_deg") a.angle_max_deg = v;
    else if (k == "rate_deg_s") a.rate_deg_s = v;
    else if (k == "tau_s") a.tau_s = v;
    else if (k == "mass") a.mass_kg = v;
    else if (k == "spring") a.spring_n_m = v;
    else if (k == "damper") a.damper_n_s_m = v;
    else if (k == "stroke") a.stroke_m = v;
    else if (k == "bump_factor") a.bump_factor = v;
    else if (k == "rated_load") a.rated_load_n = v;
    else throw std::invalid_argument("unknown arm value: " + k);
}

struct Capture {
    Approach ap;
    Sensing se;
    ArmLogic arms;
};

bool set_capture(Capture& c, const std::string& g, const std::string& k, double v) {
    if (g == "approach") {
        Approach& a = c.ap;
        const std::map<std::string, double*> m{
            {"max_thrust", &a.max_thrust_n},   {"throttle_min", &a.throttle_min},     {"throttle_max", &a.throttle_max},
            {"thrust_tau", &a.thrust_tau_s},   {"torque_max", &a.torque_max_nm},      {"att_wn", &a.att_wn},
            {"att_zeta", &a.att_zeta},         {"guidance_hz", &a.guidance_hz},       {"lat_wn", &a.lat_wn},
            {"lat_zeta", &a.lat_zeta},         {"a_lat_max", &a.a_lat_max}, {"v_lat_max", &a.v_lat_max_m_s}, {"h_clear", &a.h_clear_m},
            {"clear_corridor", &a.clear_corridor_m}, {"h_tau", &a.h_tau_s}, {"corridor_v", &a.corridor_v_m_s},           {"k_v", &a.k_v},
            {"h_align", &a.h_align_m},         {"v_descent", &a.v_descent_m_s},       {"v_max", &a.v_max_m_s},
            {"a_brake", &a.a_brake_m_s2},      {"corridor", &a.corridor_m},           {"corridor_x", &a.corridor_x_m}, {"tilt_max_deg", &a.tilt_max_deg},
            {"abort_height", &a.abort_height_m}, {"abort_lateral", &a.abort_lateral_m}, {"abort_lateral_x", &a.abort_lateral_x_m}, {"abort_tilt_deg", &a.abort_tilt_deg},
            {"support_fraction", &a.support_fraction}, {"support_s", &a.support_s}};
        const auto it = m.find(k);
        if (it == m.end()) throw std::invalid_argument("unknown approach value: " + k);
        *it->second = v;
        return true;
    }
    if (g == "sensing") {
        Sensing& s = c.se;
        if (k == "seed") {
            if (v < 0.0 || v != std::floor(v)) throw std::invalid_argument("sensing.seed must be a whole number >= 0");
            s.seed = static_cast<std::uint64_t>(v);
            return true;
        }
        const std::map<std::string, double*> m{{"rate_hz", &s.rate_hz},       {"pos_sigma", &s.pos_sigma_m},
                                               {"vel_sigma", &s.vel_sigma_m_s}, {"bias_x", &s.pos_bias_m.x},
                                               {"bias_y", &s.pos_bias_m.y},     {"bias_z", &s.pos_bias_m.z},
                                               {"att_sigma_deg", &s.att_sigma_deg}, {"rate_sigma_deg_s", &s.rate_sigma_deg_s},
                                               {"filter_tau", &s.filter_tau_s}};
        const auto it = m.find(k);
        if (it == m.end()) throw std::invalid_argument("unknown sensing value: " + k);
        *it->second = v;
        return true;
    }
    if (g == "arms") {
        ArmLogic& a = c.arms;
        if (k == "open_deg") a.open_deg = v;
        else if (k == "lead_s") a.lead_s = v;
        else if (k == "clearance") a.clearance_m = v;
        else if (k == "delay0") a.delay_s[0] = v;
        else if (k == "delay1") a.delay_s[1] = v;
        else if (k == "enabled0") a.enabled[0] = v != 0.0;
        else if (k == "enabled1") a.enabled[1] = v != 0.0;
        else throw std::invalid_argument("unknown arms value: " + k);
        return true;
    }
    return false;
}

void set_value(Tower& tw, Interface& ve, const std::string& name, double v, Capture* cap = nullptr) {
    const auto dot = name.find('.');
    if (dot == std::string::npos) throw std::invalid_argument("bad name: " + name);
    const std::string g = name.substr(0, dot), k = name.substr(dot + 1);
    if (cap && set_capture(*cap, g, k, v)) return;
    if (g == "tower") {
        if (k == "carriage_height") tw.carriage_height_m = v;
        else if (k == "catch_x") tw.catch_x_m = v;
        else if (k == "gravity") tw.gravity = v;
        else throw std::invalid_argument("unknown tower value: " + k);
    } else if (g == "column") {
        const int i = static_cast<int>(num(k));
        if (i < 0 || i > 5) throw std::invalid_argument("column index 0..5");
        tw.column[static_cast<std::size_t>(i)] = v;
    } else if (g == "contact") {
        if (k == "stiffness") tw.contact.stiffness_n_m = v;
        else if (k == "damping") tw.contact.damping_n_s_m = v;
        else if (k == "ramp") tw.contact.ramp_m = v;
        else if (k == "friction") tw.contact.friction = v;
        else if (k == "friction_velocity") tw.contact.friction_velocity_m_s = v;
        else throw std::invalid_argument("unknown contact value: " + k);
    } else if (g == "arm") {
        set_arm(tw.arms[0], k, v);
        set_arm(tw.arms[1], k, v);
    } else if (g == "arm0" || g == "arm1") {
        set_arm(tw.arms[g == "arm0" ? 0 : 1], k, v);
    } else if (g == "vehicle") {
        if (k == "mass") ve.mass_kg = v;
        else if (k == "length") ve.length_m = v;
        else if (k == "diameter") ve.diameter_m = v;
        else if (k == "x_cg") ve.x_cg_m = v;
        else if (k == "i_axial") ve.i_axial = v;
        else if (k == "i_trans") ve.i_trans = v;
        else throw std::invalid_argument("unknown vehicle value: " + k);
    } else if (g == "hp0" || g == "hp1") {
        Hardpoint& h = ve.hardpoints[g == "hp0" ? 0 : 1];
        if (k == "station") h.station_m = v;
        else if (k == "azimuth_deg") h.azimuth_deg = v;
        else if (k == "protrusion") h.protrusion_m = v;
        else if (k == "radius") h.radius_m = v;
        else throw std::invalid_argument("unknown hardpoint value: " + k);
    } else {
        throw std::invalid_argument("unknown group: " + g);
    }
}

int run(const std::vector<std::string>& a) {
    Tower tw;
    Interface ve;
    ve.name = "vehicle";
    ve.hardpoints[1].azimuth_deg = 180.0;
    S s{};
    bool have_state = false;
    Inputs in;
    double dt = 0.0, duration = 0.0, clearance = -1.0;
    std::string csv;
    Capture cap;
    const std::string mode = a.empty() ? "" : a[0];
    for (std::size_t k = 1; k < a.size(); ++k) {
        const std::string& x = a[k];
        auto need = [&](std::size_t n) {
            if (k + n >= a.size()) throw std::invalid_argument("missing values after " + x);
        };
        if (x == "--set") {
            need(2);
            set_value(tw, ve, a[k + 1], num(a[k + 2]), &cap);
            k += 2;
        } else if (x == "--state") {
            need(19);
            for (std::size_t i = 0; i < 19; ++i) s[i] = num(a[k + 1 + i]);
            k += 19;
            have_state = true;
        } else if (x == "--cmd") {
            need(2);
            in.angle_cmd_rad = {num(a[k + 1]), num(a[k + 2])};
            k += 2;
        } else if (x == "--thrust") {
            need(3);
            in.thrust_T = {num(a[k + 1]), num(a[k + 2]), num(a[k + 3])};
            k += 3;
        } else if (x == "--dt") {
            need(1);
            dt = num(a[++k]);
        } else if (x == "--duration") {
            need(1);
            duration = num(a[++k]);
        } else if (x == "--csv") {
            need(1);
            csv = a[++k];
        } else if (x == "--clearance") {
            need(1);
            clearance = num(a[++k]);
        } else {
            throw std::invalid_argument("unknown option: " + x);
        }
    }
    tw.validate();
    ve.validate();
    if (mode == "gap") {
        if (clearance < 0.0) throw std::invalid_argument("gap needs --clearance");
        std::printf("{\"ok\": true, \"gap_angle_rad\": [%.17g, %.17g]}\n", gap_angle(tw, 0, ve, clearance), gap_angle(tw, 1, ve, clearance));
        return 0;
    }
    if (mode == "capture") {
        if (!have_state || !(dt > 0.0) || !(duration > 0.0)) throw std::invalid_argument("capture needs --state, --dt > 0 and --duration > 0");
        const CaptureRun R = fly_capture(tw, ve, cap.ap, cap.se, cap.arms, s, duration, dt);
        if (!csv.empty()) {
            std::ofstream f(csv);
            f << "t,x,y,z,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz,th0,z0,zd0,th1,z1,zd1,e_damp,e_fric,e_arm,thrust\n";
            char b[64];
            for (const auto& r : R.trace) {
                for (std::size_t i = 0; i < r.size(); ++i) {
                    std::snprintf(b, sizeof b, "%s%.17g", i ? "," : "", r[i]);
                    f << b;
                }
                f << "\n";
            }
        }
        auto pair = [](const std::array<double, 2>& p) {
            char b[96];
            std::snprintf(b, sizeof b, "[%.17g, %.17g]", p[0], p[1]);
            return std::string(b);
        };
        std::printf("{\"ok\": true, \"outcome\": \"%s\", \"t_end\": %.17g, \"state_end\": [", R.outcome.c_str(), R.t_end);
        for (std::size_t i = 0; i < 22; ++i) std::printf("%s%.17g", i ? ", " : "", R.state_end[i]);
        std::printf("], \"first_contact_s\": %.17g, \"lateral_error_at_contact_m\": %.17g, \"vertical_speed_at_contact_m_s\": %.17g, "
                    "\"lateral_speed_at_contact_m_s\": %.17g, \"tilt_at_contact_deg\": %.17g, \"tilt_rate_at_contact_deg_s\": %.17g, "
                    "\"cutoff_s\": %.17g, \"abort_s\": %.17g, \"first_strike_s\": %.17g, \"arm_command_s\": %s, \"arms_closed_s\": %s, "
                    "\"max_arm_load_n\": %s, \"min_arm_z_m\": %s, \"hover_margin\": %.17g, \"meas_pos_err_rms_m\": %.17g, "
                    "\"filt_pos_err_rms_m\": %.17g, \"max_abs_ey_closing_m\": %.17g, \"seat_height_m\": %.17g, \"label\": \"DC-1 increment 2: placeholder sensing, guidance and arm timing (UNRESOLVED)\"}\n",
                    R.first_contact_s, R.lateral_error_at_contact_m, R.vertical_speed_at_contact_m_s, R.lateral_speed_at_contact_m_s,
                    R.tilt_at_contact_deg, R.tilt_rate_at_contact_deg_s, R.cutoff_s, R.abort_s, R.first_strike_s, pair(R.arm_command_s).c_str(),
                    pair(R.arms_closed_s).c_str(), pair(R.max_arm_load_n).c_str(), pair(R.min_arm_z_m).c_str(), R.hover_margin,
                    R.meas_pos_err_rms_m, R.filt_pos_err_rms_m, R.max_abs_ey_closing_m, seat_height(tw, ve));
        return 0;
    }
    if (mode != "run") throw std::invalid_argument("mode must be run, gap or capture");
    if (!have_state || !(dt > 0.0) || !(duration > 0.0)) throw std::invalid_argument("run needs --state, --dt > 0 and --duration > 0");
    const long n = static_cast<long>(std::llround(duration / dt));
    const double e0 = energy(tw, ve, s);
    double max_load[2] = {0.0, 0.0}, min_z[2] = {0.0, 0.0}, max_depth = 0.0, first_contact = -1.0, first_strike = -1.0;
    std::ofstream f;
    if (!csv.empty()) {
        f.open(csv);
        f << "t,x,y,z,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz,th0,z0,zd0,th1,z1,zd1,e_damp,e_fric,e_arm,load0,load1,strike\n";
    }
    auto row = [&](double t, const S& st, const Loads& L) {
        if (!f.is_open()) return;
        char b[64];
        std::snprintf(b, sizeof b, "%.17g", t);
        f << b;
        for (std::size_t i = 0; i < 22; ++i) {
            std::snprintf(b, sizeof b, ",%.17g", st[i]);
            f << b;
        }
        std::snprintf(b, sizeof b, ",%.17g,%.17g,%d\n", L.arm_load_n[0], L.arm_load_n[1], L.strike ? 1 : 0);
        f << b;
    };
    const std::array<double, 2> rates0{swing_rate(tw, in, s, 0), swing_rate(tw, in, s, 1)};
    row(0.0, s, loads(tw, ve, s, rates0));
    for (long k = 1; k <= n; ++k) {
        s = rk4(tw, ve, in, s, dt);
        const double t = static_cast<double>(k) * dt;
        const std::array<double, 2> rates{swing_rate(tw, in, s, 0), swing_rate(tw, in, s, 1)};
        const Loads L = loads(tw, ve, s, rates);
        for (int i = 0; i < 2; ++i) {
            max_load[i] = std::max(max_load[i], L.arm_load_n[static_cast<std::size_t>(i)]);
            min_z[i] = std::min(min_z[i], s[i == 0 ? Z0 : Z1]);
            for (const auto& c : L.hp[static_cast<std::size_t>(i)]) {
                if (c.active) {
                    max_depth = std::max(max_depth, c.depth);
                    if (first_contact < 0.0) first_contact = t;
                }
            }
        }
        if (L.strike && first_strike < 0.0) first_strike = t;
        if (k % std::max(1L, static_cast<long>(std::llround(0.01 / dt))) == 0 || k == n) row(t, s, L);
    }
    const double e1 = energy(tw, ve, s);
    const double lost = s[EDAMP] + s[EFRIC] + s[EARM];
    std::printf("{\"ok\": true, \"steps\": %ld, \"dt\": %.17g, \"state_end\": [", n, dt);
    for (std::size_t i = 0; i < 22; ++i) std::printf("%s%.17g", i ? ", " : "", s[i]);
    std::printf("], \"max_arm_load_n\": [%.17g, %.17g], \"min_arm_z_m\": [%.17g, %.17g], \"max_hardpoint_depth_m\": %.17g, "
                "\"first_contact_s\": %.17g, \"first_strike_s\": %.17g, \"energy_start_j\": %.17g, \"energy_end_j\": %.17g, "
                "\"losses_j\": {\"contact_damping\": %.17g, \"friction\": %.17g, \"arm_dampers\": %.17g}, \"energy_balance_j\": %.17g, "
                "\"label\": \"DC-1: placeholder tower, arms, contact and capture interface (UNRESOLVED)\"}\n",
                max_load[0], max_load[1], min_z[0], min_z[1], max_depth, first_contact, first_strike, e0, e1, s[EDAMP], s[EFRIC], s[EARM],
                e1 + lost - e0);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        return run(std::vector<std::string>(argv + 1, argv + argc));
    } catch (const std::exception& e) {
        std::printf("{\"ok\": false, \"reason\": \"%s\"}\n", e.what());
        return 2;
    }
}
