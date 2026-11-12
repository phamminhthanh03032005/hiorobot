using System.IO;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace LocalizbotDashboard;
public partial class App : Application
{
    protected override void OnStartup(StartupEventArgs e)
    {
        base.OnStartup(e);
        var window=new MainWindow();MainWindow=window;window.Show();
        if(e.Args.Contains("--demo")||e.Args.Contains("--smoke-test"))
            window.Dispatcher.InvokeAsync(()=>window.StartDemo());
        if(e.Args.Contains("--smoke-test"))
        {
            var timer=new System.Windows.Threading.DispatcherTimer{Interval=TimeSpan.FromSeconds(2)};
            timer.Tick+=(_,_)=>
            {
                timer.Stop();
                try
                {
                    var target=new RenderTargetBitmap((int)window.ActualWidth,(int)window.ActualHeight,96,96,PixelFormats.Pbgra32);
                    target.Render(window);
                    var png=new PngBitmapEncoder();png.Frames.Add(BitmapFrame.Create(target));
                    using var file=File.Create(Path.Combine(AppContext.BaseDirectory,"dashboard-preview.png"));png.Save(file);
                }
                finally{window.Close();}
            };
            timer.Start();
        }
    }
}
