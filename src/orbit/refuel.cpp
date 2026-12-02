// refuel.cpp - DC-4c: the propellant transfer and the refuelling campaign's ledger (see refuel.hpp).
#include "orbit/refuel.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace vtvl::orbit::refuel {

namespace {
constexpr double kG0 = 9.80665;
constexpr double kDay = 86400.0;
}  // namespace

double boiloff_rate(const Settings& s) { return -std::log1p(-s.boiloff_per_day) / kDay; }

double after_boiloff(double p, double dt_s, const Settings& s) {
    if (dt_s < 0.0) throw std::invalid_argument("refuel: boil-off over a negative time");
    return p * std::exp(-boiloff_rate(s) * dt_s);
}

void transfer_state(double pd0, double pr0, double T, const Settings& s, double& pd, double& pr) {
    const double k = boiloff_rate(s), r = s.rate_kg_s, a = (1.0 - s.loss_fraction) * r;
    const double e = std::exp(-k * T), g = k > 0.0 ? -std::expm1(-k * T) / k : T;   // (1 - e^-kT) / k
    pd = pd0 * e - r * g;
    pr = pr0 * e + a * g;
}

Result fly(const Plan& p, const Settings& s) {
    if (!(s.rate_kg_s > 0.0 && s.loss_fraction >= 0.0 && s.loss_fraction < 1.0 && s.boiloff_per_day >= 0.0 &&
          s.boiloff_per_day < 1.0 && s.isp_s > 0.0)) {
        throw std::invalid_argument("refuel: invalid setting");
    }
    if (!(p.receiver.propellant_kg >= 0.0 && p.receiver.dry_kg > 0.0 && p.target_kg >= 0.0 && p.t_tli_s >= 0.0)) {
        throw std::invalid_argument("refuel: invalid receiver or target");
    }
    const double k = boiloff_rate(s), r = s.rate_kg_s, a = (1.0 - s.loss_fraction) * r;
    Result out;
    out.receiver_insert = p.receiver.propellant_kg;
    double pr = p.receiver.propellant_kg, tr = 0.0, peak = pr;
    double start = pr, boil = 0.0, burns = 0.0, lost = 0.0, donors_end = 0.0;
    double prev_end = 0.0;
    for (const auto& tk : p.tankers) {
        if (!(tk.t_contact_s >= tk.t_insert_s && tk.vehicle.dry_kg > 0.0 && tk.vehicle.propellant_kg >= 0.0 &&
              tk.vehicle.reserve_kg >= 0.0)) {
            throw std::invalid_argument("refuel: invalid tanker");
        }
        if (tk.t_contact_s < prev_end) throw std::invalid_argument("refuel: a tanker docks before the previous transfer ends");
        TankerResult tr_;
        double pd = tk.vehicle.propellant_kg, td = tk.t_insert_s;
        start += pd;
        tr_.propellant_insert = pd;
        for (const auto& b : tk.burns) {
            if (b.t_s < td || b.t_s > tk.t_contact_s || b.dv_mps < 0.0) throw std::invalid_argument("refuel: burn outside the rendezvous");
            const double q = after_boiloff(pd, b.t_s - td, s);
            tr_.boiloff_before_contact += pd - q;
            pd = q;
            td = b.t_s;
            const double m0 = tk.vehicle.dry_kg + pd, dm = -m0 * std::expm1(-b.dv_mps / (kG0 * s.isp_s));
            if (dm > pd) {
                out.reason = "a tanker runs out of propellant in its rendezvous";
                return out;
            }
            pd -= dm;
            tr_.rendezvous_propellant += dm;
            tr_.burn_propellant.push_back(dm);
        }
        {
            const double q = after_boiloff(pd, tk.t_contact_s - td, s);
            tr_.boiloff_before_contact += pd - q;
            pd = q;
        }
        tr_.propellant_contact = pd;
        boil += tr_.boiloff_before_contact;
        burns += tr_.rendezvous_propellant;
        // the receiver up to contact
        {
            const double q = after_boiloff(pr, tk.t_contact_s - tr, s);
            out.receiver_boiloff += pr - q;
            boil += pr - q;
            pr = q;
            tr = tk.t_contact_s;
        }
        // the transfer duration: what the receiver needs at the end, or the donor's reserve
        const double left = p.t_tli_s - tk.t_contact_s;
        if (left < 0.0) {
            out.reason = "a tanker docks after the TLI time";
            return out;
        }
        const double need = p.target_kg * std::exp(k * left) - pr;   // receiver's shortfall, valued at contact
        double T = 0.0;
        if (need > 0.0) {
            T = k > 0.0 ? std::log1p(k * need / a) / k : need / a;
        }
        double Tmax = 0.0;
        if (pd > tk.vehicle.reserve_kg) {
            Tmax = k > 0.0 ? -std::log((tk.vehicle.reserve_kg + r / k) / (pd + r / k)) / k : (pd - tk.vehicle.reserve_kg) / r;
        }
        if (T >= Tmax) {
            T = Tmax;
            tr_.at_reserve = true;
        }
        if (T > left) {
            out.reason = "the transfer would end after the TLI time";
            return out;
        }
        double pd1, pr1;
        transfer_state(pd, pr, T, s, pd1, pr1);
        if (tr_.at_reserve) pd1 = std::max(pd1, tk.vehicle.reserve_kg);   // round-off at the reserve
        tr_.t_start = tk.t_contact_s;
        tr_.duration = T;
        tr_.t_end = tk.t_contact_s + T;
        tr_.drawn = r * T;
        tr_.delivered = a * T;
        tr_.lost = tr_.drawn - tr_.delivered;
        tr_.boiloff_donor_during = pd - tr_.drawn - pd1;
        tr_.boiloff_receiver_during = pr + tr_.delivered - pr1;
        tr_.receiver_before = pr;
        tr_.receiver_after = pr1;
        tr_.propellant_end = pd1;
        boil += tr_.boiloff_donor_during + tr_.boiloff_receiver_during;
        out.receiver_boiloff += tr_.boiloff_receiver_during;
        lost += tr_.lost;
        donors_end += pd1;
        if (T > 0.0) out.tankers_used += 1;
        pr = pr1;
        tr = tr_.t_end;
        peak = std::max(peak, pr);
        prev_end = tr_.t_end;
        out.tankers.push_back(tr_);
    }
    {
        const double q = after_boiloff(pr, p.t_tli_s - tr, s);
        out.receiver_boiloff += pr - q;
        boil += pr - q;
        pr = q;
    }
    out.receiver_tli = pr;
    out.margin_kg = pr - p.target_kg;
    out.mass_balance_kg = start - (pr + donors_end + boil + burns + lost);
    if (p.capacity_kg > 0.0 && peak > p.capacity_kg) {
        out.reason = "over the receiver's tank capacity";
    } else if (out.margin_kg < -1e-6 * std::max(1.0, p.target_kg)) {
        out.reason = "the receiver is short of its target at TLI";
    } else {
        out.ok = true;
    }
    return out;
}

}  // namespace vtvl::orbit::refuel
