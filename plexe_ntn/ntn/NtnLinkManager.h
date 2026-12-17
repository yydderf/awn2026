//
// NtnLinkManager -- UAV-relay and LEO-satellite backup paths for platooning
// beacons (see NtnLinkManager.ned for the parameters).
//
#pragma once

#include <map>
#include <string>
#include <vector>

#include <omnetpp.h>

#include "veins/modules/messages/BaseFrame1609_4_m.h"

namespace plexe {

class BaseProtocol;

// Which network carried a beacon (also used for statistics).
enum class NtnPath { V2V = 0, UAV = 1, LEO = 2 };

class NtnLinkManager : public omnetpp::cSimpleModule {
public:
    // Global access (one instance per network, like the ConnectionManager).
    static NtnLinkManager* get();

    // Called by every vehicle's protocol at initialization.
    void registerVehicle(int id, BaseProtocol* prot);
    void unregisterVehicle(int id);

    // Failover policy accessors used by BaseProtocol.
    const std::string& policy() const { return policy_; }
    omnetpp::simtime_t detectThreshold() const { return detectThreshold_; }
    omnetpp::simtime_t holdTime() const { return holdTime_; }
    double accHeadway() const { return accHeadway_; }
    // true if the policy sends every beacon on LEO regardless of detection
    bool alwaysDuplicate() const { return policy_ == "leo_dup"; }
    // true if the policy has any backup link
    bool hasBackup() const;

    // Send a copy of `frame` (owned by the caller, not modified) from vehicle
    // `senderId` located at (x, y) to every other registered vehicle over
    // the backup path(s) selected by the policy.
    void sendBackup(int senderId, double x, double y, const veins::BaseFrame1609_4* frame);

    // A vehicle that lost its critical senders asks all others to transmit on
    // the backup path(s). The request itself travels over the backup path(s).
    void sendBackupRequest(int senderId);

    // Vehicles report their road position at every beacon (used for geometry).
    void updatePosition(int id, double x) { posX_[id] = x; }

protected:
    virtual void initialize() override;
    virtual void handleMessage(omnetpp::cMessage* msg) override;
    virtual void finish() override;

private:
    // ---- per-link models; each returns true on success and the one-way delay
    bool uavLink(double txX, double rxX, double& delay);
    bool uavHop(double groundX, double txPowerDbm, double& delay);
    bool leoLink(double& delay);

    // ---- helpers
    bool v2vUnderAttackNow() const;      // ComFASE barrage/deceptive window active?
    void loadLeoTrace(const std::string& file);
    // LEO geometry at simulation time t (interpolated from the trace)
    bool leoState(omnetpp::simtime_t t, double& elevDeg, double& slantKm, double& traceT);
    static double tr38811LosProbSuburban(double elevDeg);

    std::map<int, BaseProtocol*> vehicles_;
    std::map<int, double> posX_;

    // Shared implementation of sendBackup / sendBackupRequest:
    // frame == nullptr means "backup request".
    void deliver(int senderId, double x, const veins::BaseFrame1609_4* frame);

    // parameters
    std::string policy_;
    omnetpp::simtime_t detectThreshold_, holdTime_;
    double accHeadway_;
    std::string uavMode_;
    double uavX_, uavAlt_, uavFreq_, txCar_, txUav_, noise_, snrTh_, shadow_;
    bool uavInBand_;
    double a2gA_, a2gB_, etaLos_, etaNlos_, uavProc_, uavJitter_;
    std::string leoArch_;
    double leoOffset_, leoGw_, ulMin_, ulMax_, dlMin_, dlMax_, leoExtra_;
    double reconfPeriod_, reconfSpike_, perLos_, perNlos_;
    omnetpp::cModule* comfase_ = nullptr;

    // LEO trace: one sample per second
    std::vector<double> trElev_, trSlant_;
    std::vector<char> trHo_;

    // statistics
    long sentUav_ = 0, okUav_ = 0, sentLeo_ = 0, okLeo_ = 0, requests_ = 0;
    omnetpp::cOutVector uavDelayVec_, leoDelayVec_, leoElevVec_;

    static NtnLinkManager* instance_;
};

// Self-message carrying a beacon copy to its receiver after the link delay.
class NtnDelivery : public omnetpp::cMessage {
public:
    NtnDelivery(int dst, NtnPath path, veins::BaseFrame1609_4* f)
        : omnetpp::cMessage("ntnDelivery"), dst(dst), path(path), frame(f) {}
    ~NtnDelivery() override { delete frame; }
    int dst;
    NtnPath path;
    veins::BaseFrame1609_4* frame;   // owned until handed to the receiver; nullptr = backup request
    int src = -1;                    // sender (for requests)
};

} // namespace plexe
