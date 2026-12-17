//
// NtnLinkManager -- UAV-relay and LEO-satellite backup paths for platooning
// beacons. See NtnLinkManager.ned for parameter meanings and defaults.
//
// Link models (all per packet):
//   UAV relay  : decode-and-forward, two hops (car -> UAV -> car).
//                Air-to-ground LoS probability and excess loss from
//                Al-Hourani et al., "Optimal LAP altitude for maximum
//                coverage", IEEE WCL 2014 (suburban a=4.88, b=0.43,
//                eta_LoS=0.1 dB, eta_NLoS=21 dB), free-space path loss,
//                log-normal shadowing, SNR threshold decoding.
//                If the relay runs in the jammed band (uavInBand=true) the
//                second hop fails while the attack is active, because the
//                jammer raises the noise at the *car* receivers, which the
//                relay cannot change.
//   LEO        : satellite geometry from a SGP4 trace (gen_leo_trace.py).
//                One-way delay = propagation (2 x slant range for a
//                regenerative payload, 4 x slant range + gateway delay for a
//                transparent one) + uplink access + downlink scheduling.
//                Starlink-like global reconfiguration every 15 s with a
//                ~140 ms latency spike after each boundary.
//                LoS probability vs elevation from 3GPP TR 38.811
//                Table 6.6.1-1 (suburban); packet error rate depends on LoS.
//
#include "plexe/ntn/NtnLinkManager.h"

#include <cmath>
#include <fstream>
#include <sstream>

#include "plexe/protocols/BaseProtocol.h"

using namespace omnetpp;

namespace plexe {

Define_Module(NtnLinkManager);

NtnLinkManager* NtnLinkManager::instance_ = nullptr;

static const double C_LIGHT = 299792458.0;

NtnLinkManager* NtnLinkManager::get()
{
    return instance_;
}

bool NtnLinkManager::hasBackup() const
{
    return policy_ == "uav" || policy_ == "leo" || policy_ == "uav_leo" || policy_ == "leo_dup";
}

void NtnLinkManager::initialize()
{
    instance_ = this;
    policy_ = par("policy").stdstringValue();
    detectThreshold_ = par("detectThreshold");
    holdTime_ = par("holdTime");
    accHeadway_ = par("accHeadway");

    uavMode_ = par("uavMode").stdstringValue();
    uavX_ = par("uavX");
    uavAlt_ = par("uavAltitude");
    uavInBand_ = par("uavInBand");
    // an in-band relay operates in the 5.9 GHz ITS band
    uavFreq_ = uavInBand_ ? 5.9e9 : par("uavFreq").doubleValue();
    txCar_ = par("txPowerCar");
    txUav_ = par("txPowerUav");
    noise_ = par("noiseFloor");
    snrTh_ = par("snrThreshold");
    shadow_ = par("shadowSigma");
    a2gA_ = par("a2gA");
    a2gB_ = par("a2gB");
    etaLos_ = par("etaLos");
    etaNlos_ = par("etaNlos");
    uavProc_ = par("uavProcDelay");
    uavJitter_ = par("uavMacJitter");

    leoArch_ = par("leoArch").stdstringValue();
    leoGw_ = par("leoGatewayDelay");
    ulMin_ = par("leoUlAccessMin");
    ulMax_ = par("leoUlAccessMax");
    dlMin_ = par("leoDlSchedMin");
    dlMax_ = par("leoDlSchedMax");
    leoExtra_ = par("leoExtraDelay");
    reconfPeriod_ = par("leoReconfPeriod");
    reconfSpike_ = par("leoReconfSpike");
    perLos_ = par("leoPerLos");
    perNlos_ = par("leoPerNlos");

    comfase_ = getModuleByPath(("^." + par("comfaseModule").stdstringValue()).c_str());

    if (policy_ == "leo" || policy_ == "uav_leo" || policy_ == "leo_dup") {
        loadLeoTrace(par("leoTraceFile").stdstringValue());
        leoOffset_ = par("leoTimeOffset");
        if (leoOffset_ < 0) {
            // random start inside the 24 h trace, seeded by the run's RNG,
            // so each repetition sees a different satellite geometry
            double maxStart = trElev_.size() - 600.0;
            leoOffset_ = std::floor(uniform(0, maxStart));
        }
        recordScalar("leoTimeOffset", leoOffset_);
    }

    uavDelayVec_.setName("uavDelay");
    leoDelayVec_.setName("leoDelay");
    leoElevVec_.setName("leoElevation");
}

void NtnLinkManager::loadLeoTrace(const std::string& file)
{
    std::ifstream in(file);
    if (!in) throw cRuntimeError("NtnLinkManager: cannot open LEO trace '%s'", file.c_str());
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#' || line[0] == 't') continue;   // comment / header
        std::stringstream ss(line);
        std::string tok;
        std::vector<std::string> f;
        while (std::getline(ss, tok, ',')) f.push_back(tok);
        if (f.size() < 5) continue;
        double el = std::stod(f[2]);
        double rg = std::stod(f[3]);
        trElev_.push_back(std::isnan(el) ? -90.0 : el);
        trSlant_.push_back(std::isnan(rg) ? -1.0 : rg);
        trHo_.push_back(f[4] == "1");
    }
    if (trElev_.size() < 700) throw cRuntimeError("NtnLinkManager: LEO trace too short");
}

void NtnLinkManager::registerVehicle(int id, BaseProtocol* prot)
{
    vehicles_[id] = prot;
}

void NtnLinkManager::unregisterVehicle(int id)
{
    vehicles_.erase(id);
}

bool NtnLinkManager::v2vUnderAttackNow() const
{
    if (!comfase_) return false;
    bool jam = comfase_->par("barrageJammingAttack").boolValue() || comfase_->par("deceptiveJammingAttack").boolValue() || comfase_->par("destructiveInterferenceAttack").boolValue();
    if (!jam) return false;
    simtime_t now = simTime();
    return now >= comfase_->par("attackStartTime").doubleValue() && now <= comfase_->par("attackEndTime").doubleValue();
}

// ---------------------------------------------------------------- UAV ----

// One air-to-ground hop between a car at road coordinate groundX and the UAV.
bool NtnLinkManager::uavHop(double groundX, double txPowerDbm, double& delay)
{
    double ux = (uavMode_ == "fixed") ? uavX_ : groundX;   // escort: right above
    double r = std::fabs(groundX - ux);
    double d = std::sqrt(r * r + uavAlt_ * uavAlt_);
    double thetaDeg = std::atan2(uavAlt_, r) * 180.0 / M_PI;
    // Al-Hourani: P_LoS = 1 / (1 + a exp(-b (theta - a)))
    double pLos = 1.0 / (1.0 + a2gA_ * std::exp(-a2gB_ * (thetaDeg - a2gA_)));
    bool los = uniform(0, 1) < pLos;
    double fspl = 20 * std::log10(d) + 20 * std::log10(uavFreq_) - 147.55;
    double pl = fspl + (los ? etaLos_ : etaNlos_) + normal(0, shadow_);
    double snr = txPowerDbm - pl - noise_;
    // per-hop delay: propagation + 200 B at 6 Mb/s + random channel access
    delay = d / C_LIGHT + 200 * 8 / 6e6 + uniform(0, uavJitter_);
    return snr >= snrTh_;
}

// ---------------------------------------------------------------- LEO ----

double NtnLinkManager::tr38811LosProbSuburban(double elevDeg)
{
    // 3GPP TR 38.811 Table 6.6.1-1, suburban & rural, LoS probability (%)
    static const double el[] = {10, 20, 30, 40, 50, 60, 70, 80, 90};
    static const double p[] = {78.2, 86.9, 91.9, 92.9, 93.5, 94.0, 94.9, 95.2, 99.8};
    if (elevDeg <= el[0]) return p[0] / 100;
    for (int i = 0; i < 8; i++) {
        if (elevDeg <= el[i + 1]) {
            double w = (elevDeg - el[i]) / (el[i + 1] - el[i]);
            return (p[i] + w * (p[i + 1] - p[i])) / 100;
        }
    }
    return p[8] / 100;
}

bool NtnLinkManager::leoState(simtime_t t, double& elevDeg, double& slantKm, double& traceT)
{
    traceT = leoOffset_ + t.dbl();
    size_t i = (size_t) std::floor(traceT);
    if (i + 1 >= trElev_.size()) return false;
    if (trSlant_[i] < 0 || trSlant_[i + 1] < 0) return false;   // no satellite above mask
    double w = traceT - i;
    // do not interpolate across a handover (different satellites)
    if (trHo_[i + 1]) w = 0;
    elevDeg = trElev_[i] + w * (trElev_[i + 1] - trElev_[i]);
    slantKm = trSlant_[i] + w * (trSlant_[i + 1] - trSlant_[i]);
    return true;
}

// ------------------------------------------------------------- sending ---

void NtnLinkManager::sendBackup(int senderId, double x, double y, const veins::BaseFrame1609_4* frame)
{
    Enter_Method_Silent();
    deliver(senderId, x, frame);
}

void NtnLinkManager::sendBackupRequest(int senderId)
{
    Enter_Method_Silent();
    requests_++;
    auto it = posX_.find(senderId);
    deliver(senderId, it == posX_.end() ? 0.0 : it->second, nullptr);
}

void NtnLinkManager::deliver(int senderId, double x, const veins::BaseFrame1609_4* frame)
{
    bool isRequest = (frame == nullptr);

    bool useUav = policy_ == "uav" || policy_ == "uav_leo";
    bool useLeo = policy_ == "leo" || policy_ == "uav_leo" || policy_ == "leo_dup";
    simtime_t now = simTime();

    // ---- UAV: first hop (car -> UAV) is shared by all receivers
    bool uavUpOk = false;
    double uavUpDelay = 0;
    if (useUav) {
        if (!isRequest) sentUav_++;
        uavUpOk = uavHop(x, txCar_, uavUpDelay);
    }

    // ---- LEO: uplink (car -> satellite) is shared by all receivers
    bool leoUpOk = false;
    double leoBase = 0, leoElev = 0;
    if (useLeo) {
        if (!isRequest) sentLeo_++;
        double slant, traceT;
        if (leoState(now, leoElev, slant, traceT)) {
            leoElevVec_.record(leoElev);
            double prop = slant * 1000.0 / C_LIGHT;
            double hops = (leoArch_ == "transparent") ? 4.0 : 2.0;
            leoBase = hops * prop + (leoArch_ == "transparent" ? leoGw_ : 0.0) + uniform(ulMin_, ulMax_) + leoExtra_;
            // latency spike after a 15 s reconfiguration boundary: packets
            // are held until the boundary region is over
            double phase = std::fmod(traceT, reconfPeriod_);
            if (phase < reconfSpike_) leoBase += reconfSpike_ - phase;
            bool los = uniform(0, 1) < tr38811LosProbSuburban(leoElev);
            leoUpOk = uniform(0, 1) >= (los ? perLos_ : perNlos_);
        }
    }

    for (auto& v : vehicles_) {
        int dst = v.first;
        if (dst == senderId) continue;

        if (useUav && uavUpOk) {
            double dDown;
            // receiver position: platoon members are within a few tens of
            // metres, so the sender position is used for the geometry
            bool ok = uavHop(x, txUav_, dDown);
            if (uavInBand_ && v2vUnderAttackNow()) ok = false;   // car receiver is jammed
            if (ok) {
                double d = uavUpDelay + uavProc_ + dDown;
                auto* m = new NtnDelivery(dst, NtnPath::UAV, isRequest ? nullptr : frame->dup());
                m->src = senderId;
                if (!isRequest) {
                    okUav_++;
                    uavDelayVec_.record(d);
                }
                scheduleAt(now + d, m);
            }
        }
        if (useLeo && leoUpOk) {
            bool los = uniform(0, 1) < tr38811LosProbSuburban(leoElev);
            bool ok = uniform(0, 1) >= (los ? perLos_ : perNlos_);
            if (ok) {
                double d = leoBase + uniform(dlMin_, dlMax_);
                auto* m = new NtnDelivery(dst, NtnPath::LEO, isRequest ? nullptr : frame->dup());
                m->src = senderId;
                if (!isRequest) {
                    okLeo_++;
                    leoDelayVec_.record(d);
                }
                scheduleAt(now + d, m);
            }
        }
    }
}

void NtnLinkManager::handleMessage(cMessage* msg)
{
    auto* m = check_and_cast<NtnDelivery*>(msg);
    auto it = vehicles_.find(m->dst);
    if (it != vehicles_.end() && m->frame == nullptr) {
        it->second->receiveBackupRequest(m->src);
    }
    else if (it != vehicles_.end()) {
        veins::BaseFrame1609_4* f = m->frame;
        m->frame = nullptr;   // ownership goes to the receiver
        drop(f);
        it->second->receiveBackupFrame(f, static_cast<int>(m->path));
    }
    delete m;
}

void NtnLinkManager::finish()
{
    // delivery ratios are per (sender, receiver) pair
    recordScalar("uavSent", sentUav_);
    recordScalar("uavDelivered", okUav_);
    recordScalar("leoSent", sentLeo_);
    recordScalar("leoDelivered", okLeo_);
    recordScalar("backupRequests", requests_);
    instance_ = nullptr;
}

} // namespace plexe
