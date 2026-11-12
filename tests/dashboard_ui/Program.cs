using System.Reflection;
using System.Text.Json;
using System.Windows.Controls;
using LocalizbotDashboard;

internal static class Program
{
    [STAThread]
    private static void Main()
    {
        // Actual WPF controls, synthetic status only: never connects to a robot.
        var window = new MainWindow();
        var linear = (Slider)window.FindName("LinearSpeed");
        var angular = (Slider)window.FindName("AngularSpeed");
        void Check(bool value, string message)
        { if (!value) throw new Exception(message); }
        void Status(bool ready)
        {
            var data = JsonSerializer.SerializeToElement(new
            {
                drive_protocol = 2, release_version = 5, drive_lease = "fixture",
                generation = 1, ready, busy = false, mode = "mapping",
                base_active = true, imu_ready = true, scan = true, slam_active = true,
                reason = "Cho phep dieu khien", maps = Array.Empty<string>(),
                max_linear = .35, max_angular = 2.0
            });
            typeof(MainWindow).GetMethod("ApplyStatus", BindingFlags.Instance | BindingFlags.NonPublic)!
                .Invoke(window, [data]);
        }
        try
        {
            Check(window.FindName("StopChecked") is null, "Bench checkbox still exists");
            Check(linear.Value == .25 && angular.Value == .8, "Incorrect defaults");
            Status(false);
            Check(linear.Maximum == .35 && angular.Maximum == 2.0, "Limits still locked");
            linear.Value = .32; angular.Value = 1.25;
            Status(true); Status(false);
            Check(linear.Value == .32 && angular.Value == 1.25, "Fault reset selected speed");
            var disconnect = (Task)typeof(MainWindow)
                .GetMethod("Disconnect", BindingFlags.Instance | BindingFlags.NonPublic)!.Invoke(window, null)!;
            disconnect.GetAwaiter().GetResult();
            Status(false); Status(true);
            Check(linear.Value == .32 && angular.Value == 1.25, "Reconnect reset selected speed");
            Console.WriteLine("PASS: WPF has no bench checkbox; defaults/ranges correct; fault and reconnect retain speed");
        }
        finally { window.Close(); }
    }
}
