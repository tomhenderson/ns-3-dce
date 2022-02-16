#include <string>
#include <vector>
#include <iostream>
#include <fstream>
#include "ns3/dce-module.h"
#include "ns3/core-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/internet-module.h"
#include "ns3/network-module.h"
#include "ns3/data-rate.h"
#include "ns3/applications-module.h"

using namespace ns3;

static std::string Ipv4AddressToString (Ipv4Address ad)
{
  std::ostringstream oss;
  ad.Print (oss);
  return oss.str ();
}

int main (int argc, char *argv[])
{
  Config::SetDefault ("ns3::Ipv4L3Protocol::DefaultTtl", UintegerValue (255));
  std::string delay = "1ns";
  std::string rate = "1000Mbps";
  uint32_t datarate = 100000000; // 100 Mbps
  uint32_t nHops = 1;
  CommandLine cmd;
  bool useKernel = true;
  bool useNs3 = false;
  cmd.AddValue ("delay", "link delay", delay);
  cmd.AddValue ("bandwidth", "link bandwidth", rate);
  cmd.AddValue ("datarate", "datarate (bps)", datarate);
  cmd.AddValue ("nHops", "number of hops between source and destination", nHops);
  cmd.AddValue ("kernel", "Use kernel linux IP stack.", useKernel);
  cmd.AddValue ("ns3", "Use only ns-3.", useNs3);
  cmd.Parse (argc, argv);

  NodeContainer nodes;
  nodes.Create (nHops + 1);

  PointToPointHelper p2p;
  p2p.SetDeviceAttribute ("DataRate", StringValue (rate));
  p2p.SetChannelAttribute ("Delay", StringValue (delay));
  std::vector<NetDeviceContainer> devs;
  for (uint32_t i = 0; i < nHops; i++)
    {
      NodeContainer linkNodes;
      linkNodes.Add (nodes.Get (i));
      linkNodes.Add (nodes.Get (i + 1));
      NetDeviceContainer dev = p2p.Install (linkNodes);
      devs.push_back (dev);
    }

  DceManagerHelper dceManager;

  if (!useKernel || useNs3)
    {
      InternetStackHelper stack;
      stack.Install (nodes);
    }
  else
    {
      dceManager.SetNetworkStack ("ns3::LinuxSocketFdFactory", "Library", StringValue ("liblinux.so"));
      LinuxStackHelper stack;
      stack.Install (nodes);
    }

  // ip address assignment
  Ipv4AddressHelper ipv4;
  std::vector<Ipv4InterfaceContainer> interfaces;
  ipv4.SetBase ("10.1.1.0", "255.255.255.0");
  for (std::vector<NetDeviceContainer>::const_iterator i = devs.begin (); i != devs.end (); ++i)
    {
      Ipv4InterfaceContainer interface = ipv4.Assign (*i);
      interfaces.push_back (interface);
      ipv4.NewNetwork ();
    }

  // setup ip routes
  // Ipv4GlobalRoutingHelper::PopulateRoutingTables ();


  // start the ping binaries.
  if (!useNs3)
    {
      dceManager.Install (nodes);
    }

  Ipv4Address serverAddress = interfaces[nHops - 1].GetAddress (1, 0);
  Ipv4Address clientAddress = interfaces[0].GetAddress (0, 0);

  if (useKernel && !useNs3)
    {
      // Set the routes
      for (uint32_t n = 0; n < nHops + 1; n++)
        {
          if (n < nHops)
            {
              Ipv4Address monte = interfaces[n].GetAddress (0, 0);
              LinuxStackHelper::RunIp (nodes.Get (n), Seconds (0.1), "route add "
                                       + Ipv4AddressToString (serverAddress) + "/32 via " + Ipv4AddressToString (monte));
            }
          if (n > 1)
            {
              Ipv4Address desc = interfaces[n - 1].GetAddress (1, 0);
              LinuxStackHelper::RunIp (nodes.Get (n), Seconds (0.1), "route add "
                                       + Ipv4AddressToString (clientAddress) + "/32 via " + Ipv4AddressToString (desc));
            }
        }
    }
  else
    {
      Ipv4GlobalRoutingHelper::PopulateRoutingTables ();
    }

  DceApplicationHelper process;
  process.SetStackSize (1 << 16);
  ApplicationContainer apps;

  Ptr<Node> serverNode = nodes.Get (nHops);
  Ptr<Node> clientNode = nodes.Get (0);
  //Ipv4Address serverAddress = interfaces[nHops-1].GetAddress (1, 0);

  std::ostringstream oss;

  uint32_t packets = 0;
  if (useNs3)
    {
      uint16_t port = 4000;
      UdpServerHelper server (port);
      apps = server.Install (serverNode);
      apps.Start (Seconds (1.0));
      apps.Stop (Seconds (103.0));

      UdpClientHelper client (serverAddress, port);
      client.SetAttribute ("PacketSize", UintegerValue (1470));
      // convert datarate into number of packets and interval per packet
      if (datarate == 100000000)
        {
          packets = 850343;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (117500)));
        }
      else if (datarate == 90000000)
        {
          packets = 765308;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (130600)));
        }
      else if (datarate == 80000000)
        {
          packets = 680355;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (146900)));
        }
      else if (datarate == 70000000)
        {
          packets = 595239;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (168000)));
        }
      else if (datarate == 60000000)
        {
          packets = 510205;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (196000)));
        }
      else if (datarate == 50000000)
        {
          packets = 425269;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (235100)));
        }
      else if (datarate == 45000000)
        {
          packets = 382753;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (261200)));
        }
      else if (datarate == 40000000)
        {
          packets = 340236;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (293900)));
        }
      else if (datarate == 35000000)
        {
          packets = 297619;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (336000)));
        }
      else if (datarate == 30000000)
        {
          packets = 255202;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (391800)));
        }
      else if (datarate == 25000000)
        {
          packets = 212656;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (470200)));
        }
      else if (datarate == 20000000)
        {
          packets = 170168;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (587600)));
        }
      else if (datarate == 15000000)
        {
          packets = 127651;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (783300)));
        }
      else if (datarate == 10000000)
        {
          packets = 85100;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (1175000)));
        }
      else if (datarate == 5000000)
        {
          packets = 42617;
          client.SetAttribute ("Interval", TimeValue (NanoSeconds (2346400)));
        }
      client.SetAttribute ("MaxPackets", UintegerValue (packets));
      apps = client.Install (clientNode);
      apps.Start (Seconds (2.0));
      apps.Stop (Seconds (102.0));
    }
  else
    {
  process.SetBinary ("udp-perf");
  process.AddArgument ("--duration=100");
  oss << "--nodes=" << (nHops + 1);
  process.AddArgument (oss.str ().c_str ());
  apps = process.Install (serverNode);
  apps.Start (Seconds (1.0));

  process.SetBinary ("udp-perf");
  process.ResetArguments ();
  process.AddArgument ("--client");
  process.AddArgument (oss.str ().c_str ());
  oss.clear ();
  oss.str ("");
  oss << "--host=" << Ipv4AddressToString (serverAddress);
  process.AddArgument (oss.str ().c_str ());
  oss.clear ();
  oss.str ("");
  oss << "--bandwidth=" << datarate;
  process.AddArgument (oss.str ().c_str ());
  process.AddArgument ("--duration=100");
  apps = process.Install (clientNode);
  apps.Start (Seconds (2.0));
    }

  //p2p.EnablePcapAll ("dce-udp-perf");

  Simulator::Stop (Seconds (104.0));
  Simulator::Run ();

  if (useNs3)
    {
      std::cout << -1 << "         "
        << nHops << "         " 
        << float(datarate)/1e6 << "        "
        << packets << "   ";  // leave unterminated for execution time appending
      Simulator::Destroy ();
      return 0;
    }

  std::vector <ProcStatus> v = dceManager.GetProcStatus ();

  for (std::vector <ProcStatus>::iterator i = v.begin (); i != v.end () ; ++i)
    {
      ProcStatus st = *i;
      const char *interest = "udp-perf";
      if (st.GetCmdLine ().compare (0, strlen (interest), interest) == 0)
        {
          if (0 != st.GetNode ())
            {
              // This is the server
              char stdoutname[1024];
              sprintf (stdoutname, "files-%d/var/log/%d/stdout", st.GetNode (), st.GetPid ());
              unsigned long pn = 0;
              std::ifstream f;
              f.open (stdoutname, std::ifstream::in);
              if (f.bad ())
                {
                  std::cout << "Can't open file: " << stdoutname << std::endl;
                  exit (1);
                }
              std::vector<std::string> str;
              while (!f.eof ())
                {
                  std::string temp;
                  getline(f, temp);
                  str.push_back (temp);
                }
              f.close ();
              int lastwordpos = str[str.size () - 2].find_last_of (" ");
              std::string packetcount;
	      if (lastwordpos != std::string::npos)
                { // if a space exists
		  packetcount = str[str.size() - 2].substr(lastwordpos + 1, (str[str.size() - 2].length() - lastwordpos));
	        }
              else
                { 
		  packetcount = str[str.size() - 2];
	        }
              std::cout << useKernel << "         "
                << nHops << "         " 
                << float(datarate)/1e6 << "        "
                << packetcount << "   ";  // leave unterminated for execution time appending
            }
        }
    }
  Simulator::Destroy ();

  return 0;
}
