using System.ComponentModel;
using System.Diagnostics;
using System.Globalization;
using System.Text.Json;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Threading;

namespace LocalizbotDashboard;

public partial class MainWindow : Window
{
    private RosbridgeClient? client;
    private readonly DispatcherTimer timer=new(){Interval=TimeSpan.FromMilliseconds(100)};
    private readonly Stopwatch clock=Stopwatch.StartNew();
    private readonly HashSet<Key> keys=[];
    private string mouseDirection="";
    private bool sending,ready,operation,demo,closing;
    private double healthTime=-100,poseTime=-100,gyroTime=-100,rangeTime=-100,odomTime=-100;
    private int generation=-1;
    private Pose2? pose;
    private Pose2 demoPose=new(0,0,0);
    private string driveLease="";
    private readonly string clientId=Guid.NewGuid().ToString("N");
    private bool requireRelease=true;

    public MainWindow()
    {InitializeComponent();timer.Tick+=Tick;timer.Start();}

    private async void Connect_Click(object sender,RoutedEventArgs e)
    {
        if(client is not null){await Disconnect();return;}
        Stop();demo=false;
        BtnConnect.IsEnabled=false;
        var next=new RosbridgeClient();client=next;
        next.Published+=(topic,msg)=>Dispatcher.BeginInvoke(()=>
        {
            if(client!=next||closing)return;
            try{Receive(topic,msg);}catch(Exception ex){TxtAction.Text="Dữ liệu chưa hợp lệ: "+ex.Message;}
        });
        next.Error+=text=>Dispatcher.BeginInvoke(()=>{if(client==next)TxtAction.Text=text;});
        next.Closed+=reason=>Dispatcher.BeginInvoke(async ()=>
        {
            if(client!=next||closing)return;
            await Disconnect();TxtConnection.Text="Mất kết nối: "+reason;
        });
        try
        {
            TxtConnection.Text="Đang kết nối…";
            await next.ConnectAsync(TxtUrl.Text.Trim());
            generation=-1;
            foreach(var sub in new[]{
                ("/dashboard/status","std_msgs/msg/String",200),
                ("/dashboard/pose","geometry_msgs/msg/PoseStamped",200),
                ("/map","nav_msgs/msg/OccupancyGrid",2000),
                ("/odometry/filtered","nav_msgs/msg/Odometry",250),
                ("/imu/ekf","sensor_msgs/msg/Imu",250),
                ("/ultrasonic/range","sensor_msgs/msg/Range",500)})
                await next.SubscribeAsync(sub.Item1,sub.Item2,sub.Item3);
            await next.SendAsync(new{op="advertise",topic="/dashboard/drive",type="std_msgs/msg/String"});
            TxtConnection.Text="Đã nối Pi · chờ trạng thái base / IMU / LiDAR / SLAM";
            BtnConnect.Content="Ngắt kết nối";BtnDemo.IsEnabled=false;
        }
        catch(Exception ex){await Disconnect();TxtConnection.Text="Không kết nối được: "+ex.Message;}
        finally{BtnConnect.IsEnabled=true;}
    }

    private async Task Disconnect()
    {
        Stop();var previous=client;
        try{if(previous?.IsOpen==true)await SendVelocity(0,0);}catch{}
        client=null;if(previous is not null)await previous.DisposeAsync();
        ready=false;healthTime=-100;keys.Clear();mouseDirection="";
        driveLease="";requireRelease=true;
        poseTime=-100;pose=null;
        TxtX.Text=TxtY.Text=TxtYaw.Text="—";
        Map.PoseFresh=false;Map.InvalidateVisual();
        BtnConnect.Content="Kết nối";BtnDemo.IsEnabled=true;
        TxtConnection.Text="Đã ngắt kết nối";TxtHealth.Text="Không có dữ liệu mới từ Pi";
        DriveControls.IsEnabled=false;
    }

    private void Receive(string topic,JsonElement msg)
    {
        double now=clock.Elapsed.TotalSeconds;
        switch(topic)
        {
            case "/dashboard/status":
                using(var doc=JsonDocument.Parse(msg.GetProperty("data").GetString()!))ApplyStatus(doc.RootElement);
                healthTime=now;break;
            case "/dashboard/pose":
                if(msg.GetProperty("header").GetProperty("frame_id").GetString()?.TrimStart('/')!="map")break;
                SetPose(Pose2.FromJson(msg.GetProperty("pose")));poseTime=now;break;
            case "/map":
                var map=GridMap.Parse(msg);Map.SetMap(map);
                TxtMapInfo.Text=$"{map.Width} × {map.Height} ô · {map.Resolution:F3} m/ô · map";break;
            case "/odometry/filtered":
                TxtVelocity.Text=msg.GetProperty("twist").GetProperty("twist").GetProperty("linear").GetProperty("x").GetDouble().ToString("F3");odomTime=now;break;
            case "/imu/ekf":
                TxtGyro.Text=msg.GetProperty("angular_velocity").GetProperty("z").GetDouble().ToString("F3");gyroTime=now;break;
            case "/ultrasonic/range":
                double range=msg.GetProperty("range").GetDouble();
                TxtRange.Text=double.IsFinite(range)?range.ToString("F3"):"Ngoài tầm";rangeTime=now;break;
        }
    }

    private void ApplyStatus(JsonElement state)
    {
        if(!state.TryGetProperty("drive_protocol",out var protocol)||protocol.GetInt32()!=2||
           !state.TryGetProperty("release_version",out var release)||release.GetInt32()!=5)
        {ready=false;driveLease="";Stop();requireRelease=true;TxtHealth.Text="Cần cập nhật chương trình trên Pi lên v5 trước.";return;}
        driveLease=state.GetProperty("drive_lease").GetString()??"";
        int current=state.GetProperty("generation").GetInt32();
        if(current!=generation)
        {generation=current;Map.ResetSession();pose=null;poseTime=-100;TxtX.Text=TxtY.Text=TxtYaw.Text="—";
         TxtMapInfo.Text="Chờ bản đồ từ Pi…";}
        ready=state.GetProperty("ready").GetBoolean()&&!operation;
        bool busy=state.GetProperty("busy").GetBoolean();
        string mode=state.GetProperty("mode").GetString()!;
        TxtMode.Text=mode=="localization"?"HIOROBOT · ĐỊNH VỊ TRÊN MAP ĐÃ LƯU":"HIOROBOT · QUÉT MAP";
        string health=$"Base: {(state.GetProperty("base_active").GetBoolean()?"OK":"chờ")} · "+
            $"IMU: {(state.GetProperty("imu_ready").GetBoolean()?"OK":"chờ lấy mốc")} · "+
            $"LiDAR: {(state.GetProperty("scan").GetBoolean()?"OK":"chờ")} · "+
            $"SLAM: {(state.GetProperty("slam_active").GetBoolean()?"OK":"chờ")}";
        TxtHealth.Text=health+"\n"+(ready?"Sẵn sàng điều khiển":state.GetProperty("reason").GetString());
        TxtHealth.Foreground=ready?Brushes.LightGreen:Brushes.Gold;
        if(busy||!ready){Stop();requireRelease=true;}
        var names=state.GetProperty("maps").EnumerateArray().Select(x=>x.GetString()!).ToArray();
        var old=SavedMaps.SelectedItem as string;
        if(!SavedMaps.Items.Cast<string>().SequenceEqual(names))
        {SavedMaps.ItemsSource=names;if(old is not null&&names.Contains(old))SavedMaps.SelectedItem=old;}
        // A stop/reconnect changes permission, never the selected speed or range.
        LinearSpeed.Maximum=Math.Min(.35,state.GetProperty("max_linear").GetDouble());
        AngularSpeed.Maximum=Math.Min(2.0,state.GetProperty("max_angular").GetDouble());
    }

    private void SetPose(Pose2 value)
    {
        pose=value;Map.SetPose(value);TxtX.Text=value.X.ToString("F3");TxtY.Text=value.Y.ToString("F3");
        TxtYaw.Text=$"{value.Yaw*180/Math.PI:F1}°";
    }
    private (double lin,double ang) Direction()
    {
        int lin=(keys.Contains(Key.W)?1:0)-(keys.Contains(Key.S)?1:0);
        int ang=(keys.Contains(Key.A)?1:0)-(keys.Contains(Key.D)?1:0);
        if(mouseDirection!="")
        {lin=mouseDirection=="forward"?1:mouseDirection=="backward"?-1:0;
         ang=mouseDirection=="left"?1:mouseDirection=="right"?-1:0;}
        return(lin*LinearSpeed.Value,ang*AngularSpeed.Value);
    }
    private async Task SendVelocity(double lin,double ang,bool held=false)
    {
        var current=client;if(current?.IsOpen!=true)return;
        if(driveLease=="")return;
        string data=JsonSerializer.Serialize(new{lease=driveLease,client=clientId,
            linear=lin,angular=ang,held});
        await current.SendAsync(new{op="publish",topic="/dashboard/drive",msg=new{data}});
    }
    private async void Tick(object? sender,EventArgs e)
    {
        double now=clock.Elapsed.TotalSeconds;
        bool physicalHeld=Keyboard.IsKeyDown(Key.W)||Keyboard.IsKeyDown(Key.A)||
            Keyboard.IsKeyDown(Key.S)||Keyboard.IsKeyDown(Key.D)||Mouse.LeftButton==MouseButtonState.Pressed;
        if(requireRelease&&!physicalHeld)requireRelease=false;
        bool healthy=demo||ready&&now-healthTime<1&&!requireRelease;
        DriveControls.IsEnabled=healthy&&!operation;
        if(!healthy){keys.Clear();mouseDirection="";requireRelease=true;}
        if(!demo&&now-healthTime>=2&&client?.IsOpen==true)
            TxtHealth.Text="Chưa có trạng thái mới từ Pi — giữ xe dừng. Xem terminal launch.";
        if(!demo)
        {
            Map.PoseFresh=now-poseTime<2;
            if(!Map.PoseFresh)TxtX.Text=TxtY.Text=TxtYaw.Text="—";
            TxtPoseState.Text=Map.PoseFresh?"Có TF map → base_link mới (chưa phải đánh giá độ chính xác)":"Chưa có vị trí mới trên map";
            if(now-gyroTime>2)TxtGyro.Text="—";if(now-rangeTime>2)TxtRange.Text="—";
            if(now-odomTime>2)TxtVelocity.Text="—";Map.InvalidateVisual();
        }
        if(sending)return;sending=true;
        try
        {
            var(lin,ang)=healthy&&!operation&&IsActive?Direction():(0.0,0.0);
            if(demo)
            {
                demoPose=new(demoPose.X+.1*lin*Math.Cos(demoPose.Yaw),demoPose.Y+.1*lin*Math.Sin(demoPose.Yaw),demoPose.Yaw+.1*ang);
                SetPose(demoPose);TxtVelocity.Text=lin.ToString("F3");TxtGyro.Text=ang.ToString("F3");
            }
            else if(client?.IsOpen==true)await SendVelocity(lin,ang,physicalHeld||keys.Count>0||mouseDirection!="");
        }
        catch(Exception ex){ready=false;requireRelease=true;Stop();TxtConnection.Text=ex.Message;}
        finally{sending=false;}
    }
    private void Stop(){keys.Clear();mouseDirection="";}
    private async void Stop_Click(object sender,RoutedEventArgs e)
    {Stop();requireRelease=true;try{await SendVelocity(0,0);}catch{}}
    private void Move_Down(object sender,MouseButtonEventArgs e)
    {
        if(!DriveControls.IsEnabled)return;
        Keyboard.ClearFocus();Focus();((Button)sender).CaptureMouse();
        mouseDirection=(string)((Button)sender).Tag;e.Handled=true;
    }
    private void Move_Up(object sender,MouseButtonEventArgs e)
    {Stop();((Button)sender).ReleaseMouseCapture();e.Handled=true;}
    private void Move_LostCapture(object sender,MouseEventArgs e)=>Stop();
    private void Window_Deactivated(object? sender,EventArgs e){Stop();requireRelease=true;}
    private void Window_KeyDown(object sender,KeyEventArgs e)
    {
        if(e.Key==Key.Escape){Stop();requireRelease=true;e.Handled=true;return;}
        if(Keyboard.FocusedElement is TextBox or ComboBox)return;
        if(e.Key==Key.Space){Stop();requireRelease=true;e.Handled=true;return;}
        if(DriveControls.IsEnabled&&e.Key is Key.W or Key.A or Key.S or Key.D){keys.Add(e.Key);e.Handled=true;}
    }
    private void Window_KeyUp(object sender,KeyEventArgs e){if(keys.Remove(e.Key))e.Handled=true;}

    private async Task Action(string action)
    {
        if(demo){TxtAction.Text="Đang xem thử: chưa gửi lệnh hoặc lưu file lên xe.";return;}
        if(operation||client?.IsOpen!=true){TxtAction.Text="Cần kết nối Pi trước.";return;}
        double x=0,y=0,yaw=0;
        if(action=="localization"&&(!Number(StartX.Text,out x)||!Number(StartY.Text,out y)||!Number(StartYaw.Text,out yaw)))
        {TxtAction.Text="Vị trí ban đầu phải là số hữu hạn, hướng tính bằng độ.";return;}
        operation=true;Stop();DriveControls.IsEnabled=false;
        try
        {
            await SendVelocity(0,0);TxtAction.Text="Đang xử lý trên Pi…";
            var result=await client.CallAsync(action,MapName.Text.Trim(),x,y,yaw*Math.PI/180);
            bool success=result.GetProperty("success").GetBoolean();
            TxtAction.Text=(success?"✓ ":"Không thực hiện: ")+result.GetProperty("message").GetString();
            using var state=JsonDocument.Parse(result.GetProperty("state_json").GetString()!);ApplyStatus(state.RootElement);
            if(success&&action=="save")MapName.Text=state.RootElement.GetProperty("map_name").GetString();
        }
        catch(Exception ex){TxtAction.Text="Chưa xác nhận thành công: "+ex.Message;}
        finally{operation=false;}
    }
    private static bool Number(string value,out double result)=>
        (double.TryParse(value,NumberStyles.Float,CultureInfo.CurrentCulture,out result)||
         double.TryParse(value,NumberStyles.Float,CultureInfo.InvariantCulture,out result))&&double.IsFinite(result);
    private async void Save_Click(object sender,RoutedEventArgs e)=>await Action("save");
    private async void Drive_Click(object sender,RoutedEventArgs e)
    {
        Stop();requireRelease=true;
        await Action("drive_enable");
    }
    private async void Refresh_Click(object sender,RoutedEventArgs e)=>await Action("list");
    private async void Load_Click(object sender,RoutedEventArgs e)=>await Action("localization");
    private async void NewMap_Click(object sender,RoutedEventArgs e)
    {
        Stop();
        if(!demo&&client?.IsOpen==true&&MessageBox.Show(
            "Mở phiên quét mới? Bản đồ hiện tại chưa lưu sẽ không giữ lại. Các file map đã lưu vẫn còn.",
            "Bản đồ mới",MessageBoxButton.OKCancel,MessageBoxImage.Question)!=MessageBoxResult.OK)return;
        await Action("mapping");
    }
    private void UsePose_Click(object sender,RoutedEventArgs e)
    {
        if(pose is not Pose2 p||!demo&&clock.Elapsed.TotalSeconds-poseTime>2){TxtAction.Text="Chưa có vị trí mới để lấy làm gợi ý.";return;}
        StartX.Text=p.X.ToString("F3");StartY.Text=p.Y.ToString("F3");StartYaw.Text=(p.Yaw*180/Math.PI).ToString("F1");
    }
    private void SavedMaps_SelectionChanged(object sender,SelectionChangedEventArgs e)
    {if(SavedMaps.SelectedItem is string name)MapName.Text=name;}
    private void Fit_Click(object sender,RoutedEventArgs e)=>Map.Fit();
    private void ClearTrail_Click(object sender,RoutedEventArgs e)=>Map.ClearTrail();
    private async void Demo_Click(object sender,RoutedEventArgs e){if(client is not null)await Disconnect();StartDemo();}
    internal void StartDemo()
    {
        demo=true;ready=true;Stop();Map.ResetSession();
        TxtMode.Text="XEM THỬ · DỮ LIỆU GIẢ · KHÔNG ĐIỀU KHIỂN XE";
        TxtConnection.Text="Không kết nối Pi — có thể thử các nút và WASD";
        TxtHealth.Text="Dữ liệu minh họa trên laptop. Không dùng để kết luận xe hoạt động.";
        TxtPoseState.Text="Vị trí minh họa";TxtRange.Text="0.750";
        const int w=160,h=120;var data=new int[w*h];
        for(int y=0;y<h;y++)for(int x=0;x<w;x++)
            data[y*w+x]=x<2||y<2||x>w-3||y>h-3||x>105&&x<125&&y>65&&y<90?100:0;
        var message=JsonSerializer.SerializeToElement(new{
            header=new{frame_id="map"},info=new{width=w,height=h,resolution=.04,
                origin=new{position=new{x=-3.2,y=-2.4,z=0},orientation=new{x=0,y=0,z=0,w=1}}},data});
        Map.SetMap(GridMap.Parse(message));Map.Fit();demoPose=new(0,0,.3);SetPose(demoPose);
        TxtMapInfo.Text="Bản đồ minh họa 6,4 × 4,8 m · 0,04 m/ô";DriveControls.IsEnabled=true;
    }
    private async void Window_Closing(object? sender,CancelEventArgs e)
    {
        if(closing)return;e.Cancel=true;closing=true;timer.Stop();Stop();await Disconnect();_ = Dispatcher.BeginInvoke(Close);
    }
}
