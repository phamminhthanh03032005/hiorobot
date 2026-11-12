using System.Text.Json;

namespace LocalizbotDashboard;

/// Coordinates remain in metres; WPF's downward Y is applied only when drawing.
public readonly record struct Pose2(double X, double Y, double Yaw)
{
    public static double YawOf(JsonElement q)
    {
        double x = q.GetProperty("x").GetDouble(), y = q.GetProperty("y").GetDouble();
        double z = q.GetProperty("z").GetDouble(), w = q.GetProperty("w").GetDouble();
        return Math.Atan2(2*(w*z+x*y), 1-2*(y*y+z*z));
    }
    public static Pose2 FromJson(JsonElement pose) => new(
        pose.GetProperty("position").GetProperty("x").GetDouble(),
        pose.GetProperty("position").GetProperty("y").GetDouble(),
        YawOf(pose.GetProperty("orientation")));
    public Pose2 Compose(Pose2 local) => new(X+Math.Cos(Yaw)*local.X-Math.Sin(Yaw)*local.Y,
        Y+Math.Sin(Yaw)*local.X+Math.Cos(Yaw)*local.Y,
        Math.Atan2(Math.Sin(Yaw+local.Yaw), Math.Cos(Yaw+local.Yaw)));
}

public sealed record GridMap(int Width, int Height, double Resolution, Pose2 Origin, byte[] Pixels)
{
    public static GridMap Parse(JsonElement msg)
    {
        if (msg.GetProperty("header").GetProperty("frame_id").GetString()?.TrimStart('/') != "map")
            throw new ArgumentException("Bản đồ phải dùng frame map.");
        var info = msg.GetProperty("info");
        int w=info.GetProperty("width").GetInt32(), h=info.GetProperty("height").GetInt32();
        double res=info.GetProperty("resolution").GetDouble();
        if (w<=0 || h<=0 || (long)w*h>16_000_000 || !double.IsFinite(res) || res<=0)
            throw new ArgumentException("Kích thước bản đồ không hợp lệ.");
        var data=msg.GetProperty("data");
        // OccupancyGrid int8[] is normally a JSON array; accept base64 for bridge variants.
        byte[]? encoded=data.ValueKind==JsonValueKind.String ? Convert.FromBase64String(data.GetString()!) : null;
        if ((encoded?.Length ?? data.GetArrayLength()) != w*h) throw new ArgumentException("Thiếu ô bản đồ.");
        var pixels=new byte[w*h*4];
        for(int i=0;i<w*h;i++)
        {
            int value=encoded is null ? data[i].GetInt32() : unchecked((sbyte)encoded[i]);
            byte shade=value<0 ? (byte)75 : value>=65 ? (byte)15 : value<=19 ? (byte)228 : (byte)(228-value*2);
            int p=((h-1-i/w)*w+i%w)*4;
            pixels[p]=pixels[p+1]=pixels[p+2]=shade; pixels[p+3]=255;
        }
        return new(w,h,res,Pose2.FromJson(info.GetProperty("origin")),pixels);
    }
    public Pose2 Centre => Origin.Compose(new(Width*Resolution/2,Height*Resolution/2,0));
}
