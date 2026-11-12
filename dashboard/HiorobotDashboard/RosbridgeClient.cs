using System.Collections.Concurrent;
using System.IO;
using System.Net.WebSockets;
using System.Text;
using System.Text.Json;

namespace LocalizbotDashboard;

/// One receive loop and one serialized writer per socket. Never queue stale drive commands.
public sealed class RosbridgeClient : IAsyncDisposable
{
    private readonly ClientWebSocket socket = new();
    private readonly CancellationTokenSource lifetime = new();
    private readonly SemaphoreSlim writer = new(1, 1);
    private readonly ConcurrentDictionary<string, TaskCompletionSource<JsonElement>> calls = new();
    public event Action<string, JsonElement>? Published;
    public event Action<string>? Closed;
    public event Action<string>? Error;
    public bool IsOpen => socket.State == WebSocketState.Open && !lifetime.IsCancellationRequested;

    public RosbridgeClient()
    {
        // Negotiate the same per-message deflate supported by rosbridge/Tornado.
        // JSON and ROS messages stay unchanged; only the wire payload is smaller.
        socket.Options.DangerousDeflateOptions = new WebSocketDeflateOptions
        { ClientContextTakeover = false, ServerContextTakeover = false };
    }

    public async Task ConnectAsync(string url)
    {
        if (!Uri.TryCreate(url, UriKind.Absolute, out var uri) || uri.Scheme is not ("ws" or "wss"))
            throw new ArgumentException("Địa chỉ cần có dạng ws://IP-Pi:9090");
        using var timeout = CancellationTokenSource.CreateLinkedTokenSource(lifetime.Token);
        timeout.CancelAfter(TimeSpan.FromSeconds(8));
        await socket.ConnectAsync(uri, timeout.Token);
        _ = ReceiveAsync();
    }

    public async Task SendAsync(object payload)
    {
        using var timeout = CancellationTokenSource.CreateLinkedTokenSource(lifetime.Token);
        timeout.CancelAfter(TimeSpan.FromSeconds(2));
        await writer.WaitAsync(timeout.Token);
        try
        {
            if (!IsOpen) throw new IOException("Đã mất kết nối tới Pi.");
            var bytes = JsonSerializer.SerializeToUtf8Bytes(payload);
            await socket.SendAsync(bytes.AsMemory(), WebSocketMessageType.Text, true, timeout.Token);
        }
        finally { writer.Release(); }
    }

    public Task SubscribeAsync(string topic, string type, int throttle = 100) => SendAsync(new
    {
        op = "subscribe", topic, type, throttle_rate = throttle, queue_length = 1,
        // rosbridge 2.7.1 auto-matches the existing ROS publisher's QoS.
        compression = "none"
    });

    public async Task<JsonElement> CallAsync(string action, string name, double x, double y, double yaw)
    {
        string id = Guid.NewGuid().ToString("N");
        var completion = new TaskCompletionSource<JsonElement>(TaskCreationOptions.RunContinuationsAsynchronously);
        calls[id] = completion;
        try
        {
            await SendAsync(new { op = "call_service", id, service = "/dashboard/command",
                type = "hiorobot/srv/DashboardCommand", timeout = 60.0,
                args = new { action, map_name = name, x, y, yaw } });
            using var timeout = CancellationTokenSource.CreateLinkedTokenSource(lifetime.Token);
            timeout.CancelAfter(TimeSpan.FromSeconds(60));
            return await completion.Task.WaitAsync(timeout.Token);
        }
        finally { calls.TryRemove(id, out _); }
    }

    private async Task ReceiveAsync()
    {
        var buffer = new byte[65536];
        string reason = "Pi đã ngắt kết nối.";
        try
        {
            while (IsOpen)
            {
                using var message = new MemoryStream();
                ValueWebSocketReceiveResult part;
                do
                {
                    part = await socket.ReceiveAsync(buffer.AsMemory(), lifetime.Token);
                    if (part.MessageType == WebSocketMessageType.Close) return;
                    if (message.Length + part.Count > 32 * 1024 * 1024)
                        throw new IOException("Gói dữ liệu lớn hơn 32 MB.");
                    message.Write(buffer, 0, part.Count);
                } while (!part.EndOfMessage);
                using var doc = JsonDocument.Parse(message.ToArray());
                var root = doc.RootElement;
                string op = root.GetProperty("op").GetString() ?? "";
                if (op == "publish")
                    Published?.Invoke(root.GetProperty("topic").GetString() ?? "", root.GetProperty("msg").Clone());
                else if (op == "service_response" && root.TryGetProperty("id", out var id) &&
                         calls.TryGetValue(id.GetString() ?? "", out var completion))
                {
                    if (root.TryGetProperty("result", out var result) && result.ValueKind == JsonValueKind.False)
                        completion.TrySetException(new IOException(root.GetRawText()));
                    else completion.TrySetResult(root.GetProperty("values").Clone());
                }
                else if (op == "status" && root.TryGetProperty("level", out var level) && level.GetString() == "error")
                    Error?.Invoke(root.TryGetProperty("msg", out var text) ? text.GetString() ?? "ROS error" : "ROS error");
            }
        }
        catch (OperationCanceledException) { reason = "Đã ngắt kết nối."; }
        catch (Exception ex) { reason = ex.Message; }
        finally
        {
            lifetime.Cancel();
            socket.Abort();
            foreach (var call in calls.Values) call.TrySetException(new IOException(reason));
            Closed?.Invoke(reason);
        }
    }

    public async ValueTask DisposeAsync()
    {
        if (!lifetime.IsCancellationRequested) lifetime.Cancel();
        socket.Abort();
        socket.Dispose();
        await Task.CompletedTask;
    }
}
