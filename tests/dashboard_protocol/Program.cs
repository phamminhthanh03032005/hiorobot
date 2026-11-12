using System.Text.Json;
using System.Net.WebSockets;
using System.Reflection;
using LocalizbotDashboard;

static void Check(bool value,string reason){if(!value)throw new Exception(reason);}
var transformed=new Pose2(1,2,Math.PI/2).Compose(new(2,0,Math.PI/2));
Check(Math.Abs(transformed.X-1)<1e-9&&Math.Abs(transformed.Y-4)<1e-9,"Rigid transform");
var payload=JsonSerializer.SerializeToElement(new{header=new{frame_id="map"},
 info=new{width=2,height=2,resolution=.025,origin=new{position=new{x=-2,y=3,z=0},orientation=new{x=0,y=0,z=0,w=1}}},data=new[]{0,100,-1,50}});
var grid=GridMap.Parse(payload);
Check(grid.Pixels[0]==75&&grid.Pixels[8]==228&&grid.Pixels[12]==15,"Grid Y flip and colours");
Check(Math.Abs(grid.Centre.X+1.975)<1e-9,"Map resolution and origin");
Console.WriteLine("PASS: 2D transforms, map origin/resolution, occupancy colours and Y flip");
if(args.Length==0)return;
bool driveJson=args.Contains("--drive-json");
if(driveJson)
 {var endpoint=new Uri(args[0]);Check(endpoint.IsLoopback&&endpoint.Port==19090,"Bench JSON check requires the isolated localhost fixture on port 19090");}
await using var client=new RosbridgeClient();
var transport=(ClientWebSocket)typeof(RosbridgeClient)
 .GetField("socket",BindingFlags.Instance|BindingFlags.NonPublic)!.GetValue(client)!;
transport.Options.CollectHttpResponseDetails=true;
var mapReceived=new TaskCompletionSource<bool>();
var poseReceived=new TaskCompletionSource<bool>();
var stateReceived=new TaskCompletionSource<bool>();
var armedReceived=new TaskCompletionSource<bool>();
string lease="";
client.Error+=text=>Console.WriteLine("ROS status: "+text);
client.Published+=(topic,msg)=>
{
 if(topic=="/map"){GridMap.Parse(msg);mapReceived.TrySetResult(true);}
 if(topic=="/dashboard/pose")
 {Check(msg.GetProperty("header").GetProperty("frame_id").GetString()=="map","Pose frame");poseReceived.TrySetResult(true);}
 if(topic=="/dashboard/status")
 {using var doc=JsonDocument.Parse(msg.GetProperty("data").GetString()!);Check(doc.RootElement.GetProperty("slam_active").GetBoolean(),"SLAM inactive");Check(doc.RootElement.GetProperty("drive_protocol").GetInt32()==2,"Old stop protocol");Check(doc.RootElement.GetProperty("release_version").GetInt32()==5,"Old Pi application");lease=doc.RootElement.GetProperty("drive_lease").GetString()!;if(doc.RootElement.GetProperty("drive_armed").GetBoolean())armedReceived.TrySetResult(true);stateReceived.TrySetResult(true);}
};
await client.ConnectAsync(args[0]);
if(args.Contains("--require-deflate"))
{
 var extensions=transport.HttpResponseHeaders?
  .Where(pair=>string.Equals(pair.Key,"Sec-WebSocket-Extensions",StringComparison.OrdinalIgnoreCase))
  .SelectMany(pair=>pair.Value).ToArray() ?? [];
 Check(extensions.Any(value=>value.Contains("permessage-deflate",StringComparison.OrdinalIgnoreCase)),
  "WebSocket compression was not negotiated");
 Console.WriteLine("PASS: permessage-deflate negotiated with rosbridge");
}
await client.SubscribeAsync("/dashboard/status","std_msgs/msg/String",100);
await client.SubscribeAsync("/dashboard/pose","geometry_msgs/msg/PoseStamped",100);
await client.SubscribeAsync("/map","nav_msgs/msg/OccupancyGrid",500);
await Task.WhenAll(mapReceived.Task,poseReceived.Task,stateReceived.Task).WaitAsync(TimeSpan.FromSeconds(20));
var result=await client.CallAsync("list","",0,0,0);
Check(result.GetProperty("success").GetBoolean(),"Dashboard list service failed");
var failed=await client.CallAsync("localization","../outside",0,0,0);
Check(!failed.GetProperty("success").GetBoolean(),"Failed operation reported success");
await client.SendAsync(new{op="advertise",topic="/dashboard/drive",type="std_msgs/msg/String"});
if(driveJson)
{
 var enabled=await client.CallAsync("drive_enable","",0,0,0);
 Check(enabled.GetProperty("success").GetBoolean(),"Fixture drive enable failed");
 for(int i=0;i<15;i++)
 {
  string zero=JsonSerializer.Serialize(new{lease,client="protocol-check",held=false,linear=0.0,angular=0.0});
  Check(zero.Contains("\"linear\":0,")&&zero.Contains("\"angular\":0}"),"Expected C# integer-form JSON zero");
  await client.SendAsync(new{op="publish",topic="/dashboard/drive",msg=new{data=zero}});
  await Task.Delay(100);
 }
 await armedReceived.Task.WaitAsync(TimeSpan.FromSeconds(2));
 var alive=await client.CallAsync("list","",0,0,0);
 Check(alive.GetProperty("success").GetBoolean(),"Server crashed after integer-form zero");
 Console.WriteLine("PASS: actual C# integer-form JSON zero while armed; ROS serializer and server remain alive");
}
string idle=JsonSerializer.Serialize(new{lease,client="protocol-check",held=false,linear=0.0,angular=0.0});
await client.SendAsync(new{op="publish",topic="/dashboard/drive",msg=new{data=idle}});
Console.WriteLine("PASS: real rosbridge JSON topics, custom service responses and zero-only leased command publication");
