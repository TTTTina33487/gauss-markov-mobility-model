#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/mobility-module.h"
#include "ns3/internet-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/applications-module.h"
#include "ns3/aodv-module.h"
#include "ns3/dsr-module.h"
#include "ns3/olsr-module.h"
#include "ns3/dsdv-module.h"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE ("FANETRouting");

int main (int argc, char *argv[])
{
    // Set default values for simulation parameters
    uint32_t nNodes = 50;
    double simulationTime = 30.0;
    double mobilitySpeed = 10.0;
    std::string routingProtocol = "AODV";

    CommandLine cmd;
    cmd.AddValue ("nNodes", "Number of nodes", nNodes);
    cmd.AddValue ("simulationTime", "Simulation time in seconds", simulationTime);
    cmd.AddValue ("mobilitySpeed", "Speed of UAVs in m/s", mobilitySpeed);
    cmd.AddValue ("routingProtocol", "Routing protocol (AODV, DSR, OLSR, DSDV)", routingProtocol);
    cmd.Parse (argc, argv);

    // Create nodes
    NodeContainer nodes;
    nodes.Create (nNodes);

    // Set up mobility model for UAVs - 修正后的部分
    MobilityHelper mobility;
    
    // 创建位置分配器
    Ptr<PositionAllocator> positionAlloc = CreateObject<RandomRectanglePositionAllocator> ();
    Ptr<UniformRandomVariable> x = CreateObject<UniformRandomVariable> ();
    x->SetAttribute ("Min", DoubleValue (0.0));
    x->SetAttribute ("Max", DoubleValue (4000.0));  // 修正拼写
    Ptr<UniformRandomVariable> y = CreateObject<UniformRandomVariable> ();  // 修正类型名
    y->SetAttribute ("Min", DoubleValue (0.0));     // 修正拼写
    y->SetAttribute ("Max", DoubleValue (4000.0));  // 修正拼写
    
    mobility.SetPositionAllocator (positionAlloc);
    
    // 设置移动模型
    mobility.SetMobilityModel ("ns3::RandomWaypointMobilityModel",
                               "Speed", StringValue ("ns3::ConstantRandomVariable[Constant=" + std::to_string(mobilitySpeed) + "]"),
                               "Pause", StringValue ("ns3::ConstantRandomVariable[Constant=2.0]"),
                               "PositionAllocator", PointerValue (positionAlloc));
    
    mobility.Install (nodes);

    // Install the internet stack with routing protocol
    InternetStackHelper stack;
    
    if (routingProtocol == "AODV")
    {
        AodvHelper aodv;
        stack.SetRoutingHelper (aodv);
        stack.Install (nodes);
    }
    else if (routingProtocol == "DSR")
    {
        DsrMainHelper dsrMain;
        DsrHelper dsr;
        stack.Install (nodes);
        dsrMain.Install (dsr, nodes);
    }
    else if (routingProtocol == "OLSR")
    {
        OlsrHelper olsr;
        stack.SetRoutingHelper (olsr);
        stack.Install (nodes);
    }
    else if (routingProtocol == "DSDV")
    {
        DsdvHelper dsdv;
        stack.SetRoutingHelper (dsdv);
        stack.Install (nodes);
    }

    // 设置点对点链接
    PointToPointHelper pointToPoint;
    pointToPoint.SetDeviceAttribute ("DataRate", StringValue ("5Mbps"));
    pointToPoint.SetChannelAttribute ("Delay", StringValue ("2ms"));

    NetDeviceContainer devices;
    devices = pointToPoint.Install (nodes);

    // 分配IP地址
    Ipv4AddressHelper address;
    address.SetBase ("10.1.1.0", "255.255.255.0");
    Ipv4InterfaceContainer interfaces = address.Assign (devices);

    // 安装应用程序
    uint16_t port = 9;
    OnOffHelper onOff ("ns3::UdpSocketFactory", 
                      InetSocketAddress (interfaces.GetAddress (nNodes - 1), port));
    onOff.SetConstantRate (DataRate ("448kb/s"));

    ApplicationContainer apps;
    apps.Add (onOff.Install (nodes.Get (0)));
    apps.Start (Seconds (1.0));
    apps.Stop (Seconds (simulationTime - 1));

    // 安装包接收器
    PacketSinkHelper sink ("ns3::UdpSocketFactory",
                          InetSocketAddress (Ipv4Address::GetAny (), port));
    apps.Add (sink.Install (nodes.Get (nNodes - 1)));

    // 启用全局路由
    Ipv4GlobalRoutingHelper::PopulateRoutingTables ();

    // 运行仿真
    Simulator::Stop (Seconds (simulationTime));
    Simulator::Run ();
    Simulator::Destroy ();

    std::cout << "Simulation completed successfully!" << std::endl;
    std::cout << "Routing Protocol: " << routingProtocol << std::endl;
    std::cout << "Number of Nodes: " << nNodes << std::endl;
    
    return 0;
}