#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/applications-module.h"
#include "ns3/aodv-module.h"
#include "ns3/energy-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/flow-monitor-module.h"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE ("AodvEnergyAwareScenario");

int main (int argc, char *argv[])
{
  bool verbose = true;
  uint32_t nodeCount = 10;
  double simulationTime = 10.0; // 10 seconds simulation time
  
  CommandLine cmd;
  cmd.AddValue ("verbose", "Enable logging", verbose);
  cmd.Parse (argc, argv);

  if (verbose)
    {
      LogComponentEnable ("Aodv", LOG_LEVEL_INFO);
      LogComponentEnable ("AodvEnergyAware", LOG_LEVEL_INFO);
    }

  // 创建节点
  NodeContainer nodes;
  nodes.Create (nodeCount);

  // 设置节点的能量模型
  EnergySourceContainer energySources;
  BasicEnergyModelHelper energyModelHelper;
  for (uint32_t i = 0; i < nodeCount; ++i)
    {
      Ptr<Node> node = nodes.Get (i);
      Ptr<EnergySource> energySource = CreateObject<ConstantEnergySource>();
      node->AggregateObject (energySource);
      energySources.Add (energySource);
    }

  // 设置移动模型（Random Waypoint Model）
  MobilityHelper mobility;
  mobility.SetPositionAllocator ("ns3::RandomRectanglePositionAllocator",
                                 "X", StringValue ("0.0|100.0"),
                                 "Y", StringValue ("0.0|100.0"));
  mobility.SetMobilityModel ("ns3::RandomWaypointMobilityModel",
                             "Speed", StringValue ("ns3::UniformRandomVariable[Min=1|Max=5]"),
                             "Pause", StringValue ("ns3::ConstantRandomVariable[Constant=0.0]"));
  mobility.Install (nodes);

  // 设置网络设备和协议栈
  PointToPointHelper p2p;
  p2p.SetDeviceAttribute ("DataRate", StringValue ("5Mbps"));
  p2p.SetChannelAttribute ("Delay", StringValue ("2ms"));
  
  NetDeviceContainer devices;
  devices = p2p.Install (nodes);
  
  InternetStackHelper stack;
  AodvHelper aodv;  // 原始AODV协议
  stack.SetRoutingHelper (aodv);  // 使用AODV协议
  stack.Install (nodes);

  // 安装应用（UDP Echo Server）
  UdpEchoServerHelper echoServer (9);
  ApplicationContainer serverApp = echoServer.Install (nodes.Get (nodeCount - 1));
  serverApp.Start (Seconds (1.0));
  serverApp.Stop (Seconds (simulationTime));

  // 安装客户端应用（UDP Echo Client）
  UdpEchoClientHelper echoClient (Ipv4Address ("255.255.255.255"), 9);
  echoClient.SetAttribute ("MaxPackets", UintegerValue (1000));
  echoClient.SetAttribute ("Interval", TimeValue (MilliSeconds (10)));
  echoClient.SetAttribute ("PacketSize", UintegerValue (1024));
  
  ApplicationContainer clientApp = echoClient.Install (nodes.Get (0));
  clientApp.Start (Seconds (2.0));
  clientApp.Stop (Seconds (simulationTime));

  // 启动仿真
  Simulator::Run ();
  Simulator::Destroy ();

  return 0;
}
