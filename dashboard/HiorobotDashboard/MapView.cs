using System.Windows;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace LocalizbotDashboard;

/// Rendering is independent of the ROS map's resolution, origin and size.
public sealed class MapView : FrameworkElement
{
    private GridMap? map;
    private BitmapSource? bitmap;
    private Pose2? robot;
    private readonly List<Pose2> trail = [];
    private double scale = 75, centreX, centreY;
    private Vector pan;
    private Point lastMouse;
    private bool panning;
    public bool PoseFresh { get; set; }

    public MapView()
    {
        Focusable = true;
        ClipToBounds = true;
        MouseWheel += (_, e) => { scale = Math.Clamp(scale*(e.Delta>0?1.2:1/1.2), 8, 2000); InvalidateVisual(); };
        MouseLeftButtonDown += (_, e) => { Focus(); panning=true; lastMouse=e.GetPosition(this); CaptureMouse(); };
        MouseLeftButtonUp += (_, _) => { panning=false; ReleaseMouseCapture(); };
        LostMouseCapture += (_, _) => panning=false;
        MouseMove += (_, e) => { if (!panning) return; var p=e.GetPosition(this); pan+=p-lastMouse; lastMouse=p; InvalidateVisual(); };
        SizeChanged += (_, _) => InvalidateVisual();
    }

    public void SetMap(GridMap value)
    {
        bool first=map is null;
        map=value;
        bitmap=BitmapSource.Create(value.Width,value.Height,96,96,PixelFormats.Bgra32,null,value.Pixels,value.Width*4);
        bitmap.Freeze();
        if(first) Fit();
        InvalidateVisual();
    }
    public void SetPose(Pose2 value)
    {
        robot=value;
        PoseFresh=true;
        if(trail.Count==0 || Math.Sqrt(Math.Pow(value.X-trail[^1].X,2)+Math.Pow(value.Y-trail[^1].Y,2))>.02)
        { if(trail.Count>=2000)trail.RemoveAt(0); trail.Add(value); }
        InvalidateVisual();
    }
    public void ClearTrail() { trail.Clear(); InvalidateVisual(); }
    public void ResetSession() { map=null; bitmap=null; robot=null; trail.Clear(); InvalidateVisual(); }
    public void Fit()
    {
        if(map is not null)
        {
            centreX=map.Centre.X; centreY=map.Centre.Y;
            double c=Math.Abs(Math.Cos(map.Origin.Yaw)), s=Math.Abs(Math.Sin(map.Origin.Yaw));
            double w=map.Width*map.Resolution, h=map.Height*map.Resolution;
            scale=Math.Clamp(Math.Min(Math.Max(100,ActualWidth-80)/(c*w+s*h),
                                     Math.Max(100,ActualHeight-100)/(s*w+c*h)),8,2000);
        }
        else if(robot.HasValue) { centreX=robot.Value.X; centreY=robot.Value.Y; }
        pan=new(); InvalidateVisual();
    }
    private Point Screen(double x,double y) => new(ActualWidth/2+pan.X+(x-centreX)*scale,
                                                   ActualHeight/2+pan.Y-(y-centreY)*scale);
    protected override void OnRender(DrawingContext dc)
    {
        dc.DrawRectangle(new SolidColorBrush(Color.FromRgb(17,20,26)),null,new Rect(RenderSize));
        var gridPen=new Pen(new SolidColorBrush(Color.FromRgb(37,45,57)),1);
        // A stable 1 m grid; limit work when the view is far outside the map.
        double left=centreX-(ActualWidth/2+pan.X)/scale;
        double top=centreY+(ActualHeight/2+pan.Y)/scale;
        for(double x=Math.Floor(left);x<left+ActualWidth/scale && x<left+300;x++)
            dc.DrawLine(gridPen,Screen(x,top),Screen(x,top-ActualHeight/scale));
        for(double y=Math.Floor(top-ActualHeight/scale);y<=top && y<top+300;y++)
            dc.DrawLine(gridPen,Screen(left,y),Screen(left+ActualWidth/scale,y));
        if(map is not null && bitmap is not null)
        {
            var start=map.Origin.Compose(new(0,map.Height*map.Resolution,0));
            var offset=Screen(start.X,start.Y);
            double k=scale*map.Resolution,c=Math.Cos(map.Origin.Yaw),s=Math.Sin(map.Origin.Yaw);
            dc.PushTransform(new MatrixTransform(new Matrix(k*c,-k*s,k*s,k*c,offset.X,offset.Y)));
            RenderOptions.SetBitmapScalingMode(this,BitmapScalingMode.NearestNeighbor);
            dc.DrawImage(bitmap,new Rect(0,0,map.Width,map.Height)); dc.Pop();
        }
        if(trail.Count>1)
        {
            var line=new StreamGeometry();
            using(var g=line.Open())
            { g.BeginFigure(Screen(trail[0].X,trail[0].Y),false,false);
              g.PolyLineTo(trail.Skip(1).Select(p=>Screen(p.X,p.Y)).ToArray(),true,false); }
            dc.DrawGeometry(null,new Pen(Brushes.DeepSkyBlue,2),line);
        }
        var origin=Screen(0,0);
        dc.DrawLine(new Pen(Brushes.IndianRed,2),origin,Screen(.3,0));
        dc.DrawLine(new Pen(Brushes.MediumSeaGreen,2),origin,Screen(0,.3));
        if(robot.HasValue)
        {
            var p=robot.Value; var pt=Screen(p.X,p.Y);
            dc.PushTransform(new TranslateTransform(pt.X,pt.Y));
            dc.PushTransform(new RotateTransform(-p.Yaw*180/Math.PI));
            double w=Math.Clamp(.30*scale,24,90),h=Math.Clamp(.20*scale,18,65);
            dc.DrawRoundedRectangle(PoseFresh?Brushes.RoyalBlue:Brushes.DimGray,
                new Pen(Brushes.LightSkyBlue,2),new Rect(-w/2,-h/2,w,h),4,4);
            var arrow=new StreamGeometry();
            using(var g=arrow.Open())
            {g.BeginFigure(new(w*.65,0),true,true);g.LineTo(new(w*.1,-h*.35),true,false);g.LineTo(new(w*.1,h*.35),true,false);}
            dc.DrawGeometry(Brushes.Gold,new Pen(Brushes.LightYellow,1),arrow); dc.Pop();dc.Pop();
        }
    }
}
