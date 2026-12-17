//
// NtnLinkManager -- backup (non-terrestrial) links for platooning beacons.
//
// One instance per network. Vehicles' BaseProtocol modules register with it.
// When a vehicle detects that its terrestrial 802.11p link (V2V) is silent
// (e.g. because of jamming), it hands copies of its beacons to this module,
// which delivers them to the other platoon members over a UAV relay and/or a
// LEO satellite path with modelled delay and loss.
//
package org.car2x.plexe.ntn;

simple NtnLinkManager
{
    parameters:
        @class(plexe::NtnLinkManager);
        @display("i=misc/satellite");

        // ---------------- failover policy ----------------
        // v2v_only      : no backup, no reaction (baseline, as in ComFASE)
        // acc_fallback : degrade CACC -> ACC when V2V is silent (no backup link)
        // uav          : fail over to the UAV relay
        // leo          : fail over to the LEO satellite path
        // uav_leo      : UAV relay and LEO in parallel (receiver keeps the first copy)
        // leo_dup      : always duplicate every beacon on LEO (no detection needed)
        string policy = default("v2v_only");
        double detectThreshold @unit(s) = default(0.3s);  // V2V silence before failover
        double holdTime @unit(s) = default(1s);           // keep backup after V2V returns
        double accHeadway @unit(s) = default(1.2s);       // headway used by acc_fallback

        // ---------------- UAV relay (amplify-and-forward-free, decode-and-forward) ----
        string uavMode = default("escort");   // escort: hovers over the platoon; fixed: at uavX
        double uavX @unit(m) = default(1500m); // fixed UAV position along the road
        double uavAltitude @unit(m) = default(100m);
        bool uavInBand = default(false);      // true: relay uses the jammed 5.9 GHz band
        double uavFreq @unit(Hz) = default(3.5GHz);   // out-of-band carrier
        double txPowerCar @unit(dBm) = default(23dBm);
        double txPowerUav @unit(dBm) = default(23dBm);
        double noiseFloor @unit(dBm) = default(-95dBm);
        double snrThreshold @unit(dB) = default(5dB); // QPSK 1/2 decoding threshold
        double shadowSigma @unit(dB) = default(4dB);  // log-normal shadowing per link
        // Al-Hourani et al. (IEEE WCL 2014) air-to-ground model, suburban
        double a2gA = default(4.88);
        double a2gB = default(0.43);
        double etaLos @unit(dB) = default(0.1dB);
        double etaNlos @unit(dB) = default(21dB);
        double uavProcDelay @unit(s) = default(2ms);   // decode + forward at the UAV
        double uavMacJitter @unit(s) = default(2ms);   // uniform channel-access delay per hop

        // ---------------- LEO path ----------------
        string leoTraceFile = default("leo_trace.csv"); // from gen_leo_trace.py
        double leoTimeOffset @unit(s) = default(-1s);   // <0: random offset per run
        string leoArch = default("regenerative");       // regenerative | transparent
        double leoGatewayDelay @unit(s) = default(10ms); // ground segment (transparent only)
        double leoUlAccessMin @unit(s) = default(2ms);  // grant-based uplink access
        double leoUlAccessMax @unit(s) = default(10ms);
        double leoDlSchedMin @unit(s) = default(1ms);
        double leoDlSchedMax @unit(s) = default(4ms);
        double leoExtraDelay @unit(s) = default(0s);    // sensitivity knob (one-way)
        double leoReconfPeriod @unit(s) = default(15s); // Starlink global reconfiguration
        double leoReconfSpike @unit(s) = default(140ms); // latency spike after each boundary
        double leoPerLos = default(0.01);   // packet error rate, LoS to satellite
        double leoPerNlos = default(0.5);   // packet error rate, blocked (trees, structures)

        // name of the ComFASE injector module (to learn when V2V is under attack)
        string comfaseModule = default("comfase");
}
