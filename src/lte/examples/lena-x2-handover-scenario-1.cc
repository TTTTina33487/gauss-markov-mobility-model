#include <iostream>
#include <vector>
#include <cmath>

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/lte-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/point-to-point-module.h"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("LenaX2HandoverMeasures");

// Callback function for UE connection establishment
void
NotifyConnectionEstablishedUe(std::string context, uint64_t imsi, uint16_t cellid, uint16_t rnti)
{
    std::cout << context << " UE IMSI " << imsi << ": connected to CellId " << cellid
              << " with RNTI " << rnti << std::endl;
}

// Callback function for UE handover start
void
NotifyHandoverStartUe(std::string context,
                      uint64_t imsi,
                      uint16_t cellid,
                      uint16_t rnti,
                      uint16_t targetCellId)
{
    std::cout << Simulator::Now().GetSeconds() << "s "
              << context << " UE IMSI " << imsi
              << ": previously connected to CellId " << cellid
              << " with RNTI " << rnti
              << ", doing handover to CellId " << targetCellId
              << std::endl;
}

// Callback function for UE handover end

static int handoverCount = 0;
static uint16_t prevCellId = 0;       
static uint16_t lastCellId = 0;       
static Time lastHandoverTime = Seconds(0);

void
NotifyHandoverEndOkUe(std::string context, uint64_t imsi, uint16_t cellid, uint16_t rnti)
{
    Time now = Simulator::Now();

    if (prevCellId != 0 &&
        cellid == prevCellId &&
        (now - lastHandoverTime) < Seconds(5))
    {
        std::cout << now.GetSeconds() << "s "
                  << "PINGPONG DETECTED! UE " << imsi
                  << " switched from Cell " << lastCellId
                  << " back to Cell " << cellid
                  << " within 5 seconds" << std::endl;
    }

    prevCellId = lastCellId;
    lastCellId = cellid;
    lastHandoverTime = now;
    handoverCount++;

    std::cout << now.GetSeconds() << "s "
              << context << " UE IMSI " << imsi
              << ": successful handover to CellId " << cellid
              << " with RNTI " << rnti << std::endl;
}

// Callback function for eNB connection establishment
void
NotifyConnectionEstablishedEnb(std::string context, uint64_t imsi, uint16_t cellid, uint16_t rnti)
{
    std::cout << context << " eNB CellId " << cellid << ": successful connection of UE with IMSI "
              << imsi << " RNTI " << rnti << std::endl;
}

// Callback function for eNB handover start
void
NotifyHandoverStartEnb(std::string context,
                       uint64_t imsi,
                       uint16_t cellid,
                       uint16_t rnti,
                       uint16_t targetCellId)
{
    std::cout << context << " eNB CellId " << cellid << ": start handover of UE with IMSI " << imsi
              << " RNTI " << rnti << " to CellId " << targetCellId << std::endl;
}

// Callback function for eNB handover end
void
NotifyHandoverEndOkEnb(std::string context, uint64_t imsi, uint16_t cellid, uint16_t rnti)
{
    std::cout << context << " eNB CellId " << cellid << ": completed handover of UE with IMSI "
              << imsi << " RNTI " << rnti << std::endl;
}

int
main(int argc, char* argv[])
{
    uint16_t numberOfEnbs = 3; // 3 eNBs
    uint16_t numberOfUes = 1;  // 1 UE
    double distance = 500.0;
    double speed = 20.0;       // UE speed
    double simTime = 75.0;     // Simulation time
    double enbTxPowerDbm = 30.0;

    Config::SetDefault("ns3::UdpClient::Interval", TimeValue(MilliSeconds(10)));
    Config::SetDefault("ns3::UdpClient::MaxPackets", UintegerValue(1000000));
    Config::SetDefault("ns3::LteHelper::UseIdealRrc", BooleanValue(true));

    Ptr<LteHelper> lteHelper = CreateObject<LteHelper>();
    Ptr<PointToPointEpcHelper> epcHelper = CreateObject<PointToPointEpcHelper>();
    lteHelper->SetEpcHelper(epcHelper);
    lteHelper->SetSchedulerType("ns3::RrFfMacScheduler");

    lteHelper->SetHandoverAlgorithmType("ns3::A3RsrpHandoverAlgorithm");
    lteHelper->SetHandoverAlgorithmAttribute("Hysteresis", DoubleValue(3.0));
    lteHelper->SetHandoverAlgorithmAttribute("TimeToTrigger", TimeValue(MilliSeconds(256)));

    NodeContainer enbNodes;
    enbNodes.Create(numberOfEnbs);
    NodeContainer ueNodes;
    ueNodes.Create(numberOfUes);

    // eNB locations: Set locations + height
    double enbHeight = 25.0;

    Ptr<ListPositionAllocator> enbPositionAlloc = CreateObject<ListPositionAllocator>();
    enbPositionAlloc->Add(Vector(  0.0,  25.0, enbHeight)); // eNB1
    enbPositionAlloc->Add(Vector(125.0, 100.0, enbHeight)); // eNB2
    enbPositionAlloc->Add(Vector(  0.0, 200.0, enbHeight)); // eNB3

    MobilityHelper enbMobility;
    enbMobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    enbMobility.SetPositionAllocator(enbPositionAlloc);
    enbMobility.Install(enbNodes);

    // UE Waypoints Set 1
    std::vector<Vector> path = {
        {  0.0,   0.0,   5.0},  // A
        { 50.0,   0.0,   5.0},  // B
        {100.0,   0.0,   5.0},  // C
        {100.0,  50.0,   5.0},  // D
        {100.0, 100.0,   5.0},  // E
        {150.0, 100.0,   5.0},  // F
        {200.0, 100.0,   5.0},  // G
        {200.0, 150.0,   5.0},  // H
        {200.0, 200.0,   5.0},  // I
        {100.0, 200.0,   5.0},  // J
        {  0.0, 200.0,   5.0}   // K
    };

    // UE uses WaypointMobilityModel, time is calculated automatically based on speed
    MobilityHelper ueMobility;
    ueMobility.SetMobilityModel("ns3::WaypointMobilityModel");
    ueMobility.Install(ueNodes);

    Ptr<WaypointMobilityModel> ueWaypoints =
        ueNodes.Get(0)->GetObject<WaypointMobilityModel>();

    double t = 0.0;
    // The first waypoint time is 0
    ueWaypoints->AddWaypoint(Waypoint(Seconds(t), path[0]));

    for (std::size_t i = 1; i < path.size(); ++i)
    {
        Vector prev = path[i - 1];
        Vector cur = path[i];
        double dx = cur.x - prev.x;
        double dy = cur.y - prev.y;
        double dz = cur.z - prev.z;
        double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        t += dist / speed; // Time required for this distance = distance / speed

        ueWaypoints->AddWaypoint(Waypoint(Seconds(t), cur));
    }

    // Install LTE devices
    Config::SetDefault("ns3::LteEnbPhy::TxPower", DoubleValue(enbTxPowerDbm));
    NetDeviceContainer enbLteDevs = lteHelper->InstallEnbDevice(enbNodes);
    NetDeviceContainer ueLteDevs = lteHelper->InstallUeDevice(ueNodes);

    // Install IP on UE
    InternetStackHelper internet;
    internet.Install(ueNodes);
    Ipv4InterfaceContainer ueIpIfaces =
        epcHelper->AssignUeIpv4Address(NetDeviceContainer(ueLteDevs));

    // Attach UE to the first eNB
    lteHelper->Attach(ueLteDevs.Get(0), enbLteDevs.Get(0));

    // Set up X2 interface
    lteHelper->AddX2Interface(enbNodes);

    // Enable trace for different layers
    lteHelper->EnablePhyTraces();
    lteHelper->EnableMacTraces();
    lteHelper->EnableRlcTraces();
    lteHelper->EnablePdcpTraces();

    // Handover-related callback connections
    Config::Connect("/NodeList/*/DeviceList/*/LteEnbRrc/HandoverStart",
                    MakeCallback(&NotifyHandoverStartEnb));
    Config::Connect("/NodeList/*/DeviceList/*/LteUeRrc/HandoverStart",
                    MakeCallback(&NotifyHandoverStartUe));
    Config::Connect("/NodeList/*/DeviceList/*/LteEnbRrc/HandoverEndOk",
                    MakeCallback(&NotifyHandoverEndOkEnb));
    Config::Connect("/NodeList/*/DeviceList/*/LteUeRrc/HandoverEndOk",
                    MakeCallback(&NotifyHandoverEndOkUe));

    Simulator::Stop(Seconds(simTime));
    Simulator::Run();
    Simulator::Destroy();

    return 0;
}
