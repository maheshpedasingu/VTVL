// refuel.hpp - DC-4c: the propellant transfer and the refuelling campaign's ledger (docs/specs/DC4_ORBITAL_REFUELLING.md,
// DC4-05, DC4-06; amendments DC4-01-A1, DC4-06-A2, DC4-06-A3, DC4-05-A1).
// ANALYSIS, HYPOTHETICAL VEHICLES (E3). Every value is an UNRESOLVED placeholder.
//
// Masses only (DC4-05-A1, 2026-12-02: the centre of mass is not computed; no tank or docking geometry exists).
// Times are seconds from the receiver's (the lunar spacecraft's) insertion.
//   - Boil-off (DC4-06): a fraction f per day of the propellant on board each vehicle while in orbit, continuous in
//     time: dp/dt = -k p with k = -ln(1 - f) / 86400 (so p(t + 1 day) = (1 - f) p(t)).
//   - Rendezvous burns (DC-4b): each impulsive, its propellant from the tanker's mass at that moment,
//     m1 = m0 exp(-|dv| / (g0 isp)).
//   - Transfer (DC4-05): the donor's propellant leaves at a constant rate r; the receiver gets (1 - loss) of it; boil-off
//     continues on both. With k as above, over a duration T:
//       donor     p_d(T) = p_d0 e^(-kT) - r (1 - e^(-kT)) / k
//       receiver  p_r(T) = p_r0 e^(-kT) + (1 - loss) r (1 - e^(-kT)) / k
//     The transfer starts at contact and stops when the receiver holds what it needs at the end of the transfer (so
//     that, after boil-off to the TLI time, it holds `target_kg`), or when the donor reaches its reserve.
// The settling thrust, fluid behaviour, docking and separation are not modelled (stated in every output).
#pragma once

#include <string>
#include <vector>

namespace vtvl::orbit::refuel {

struct Settings {
    double rate_kg_s = 50.0;        // DC4-05 (UNRESOLVED)
    double loss_fraction = 0.01;    // DC4-05 (UNRESOLVED)
    double boiloff_per_day = 0.001; // DC4-06 (UNRESOLVED)
    double isp_s = 375.0;           // the rendezvous burns (vacuum Isp, as DC-4b)
};

struct Vehicle {
    double dry_kg = 0.0;            // everything but propellant (the tanker: its dry mass plus the payload tank's structure)
    double reserve_kg = 0.0;        // propellant the vehicle keeps for itself (deorbit and landing)
    double propellant_kg = 0.0;     // on board at its insertion
};

struct Burn {
    double t_s = 0.0;               // from the receiver's insertion
    double dv_mps = 0.0;
};

struct Tanker {
    Vehicle vehicle;
    double t_insert_s = 0.0;        // its insertion, from the receiver's insertion
    double t_contact_s = 0.0;       // docking (the end of its rendezvous)
    std::vector<Burn> burns;        // its rendezvous burns, in time order, between insertion and contact
};

struct Plan {
    Vehicle receiver;
    double t_tli_s = 0.0;           // the receiver's TLI ignition
    double target_kg = 0.0;         // the receiver's propellant needed at TLI
    double capacity_kg = 0.0;       // the receiver's tank capacity (0: not checked)
    std::vector<Tanker> tankers;    // in contact-time order
};

struct TankerResult {
    double propellant_insert = 0.0, boiloff_before_contact = 0.0, rendezvous_propellant = 0.0, propellant_contact = 0.0;
    double t_start = 0.0, duration = 0.0, t_end = 0.0;
    double drawn = 0.0, delivered = 0.0, lost = 0.0;   // left the donor, reached the receiver, lost in transfer
    double boiloff_donor_during = 0.0, boiloff_receiver_during = 0.0;
    double propellant_end = 0.0;                        // the donor's, after the transfer
    double receiver_before = 0.0, receiver_after = 0.0;
    bool at_reserve = false;                            // stopped by the donor's reserve
    std::vector<double> burn_propellant;
};

struct Result {
    bool ok = false;                // the receiver holds target_kg at TLI, inside its capacity
    std::string reason;
    std::vector<TankerResult> tankers;
    double receiver_insert = 0.0, receiver_boiloff = 0.0, receiver_tli = 0.0, margin_kg = 0.0;
    int tankers_used = 0;           // tankers that transferred anything
    double mass_balance_kg = 0.0;   // (start) - (end + boil-off + burns + transfer losses): zero to round-off
};

double boiloff_rate(const Settings& s);                  // k, 1/s
double after_boiloff(double p, double dt_s, const Settings& s);
// The transfer state after T seconds (donor, receiver).
void transfer_state(double pd0, double pr0, double T, const Settings& s, double& pd, double& pr);
Result fly(const Plan& p, const Settings& s);

}  // namespace vtvl::orbit::refuel
