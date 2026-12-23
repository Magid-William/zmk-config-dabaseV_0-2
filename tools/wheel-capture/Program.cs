using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Text;
using System.Text.Json;

namespace WheelCapture;

internal static class Program
{
    private const int CaptureDefaultSeconds = 5;

    private static int Main(string[] args)
    {
        Console.OutputEncoding = Encoding.UTF8;

        var options = Options.Parse(args);
        if (options.Help)
        {
            Options.PrintHelp();
            return 0;
        }

        using var window = new CaptureWindow(options);
        if (!window.Initialize())
        {
            return 1;
        }

        if (options.Check)
        {
            Console.WriteLine("check: window, raw input, and direct input initialized");
            window.PrintDevices();
            return 0;
        }

        Console.WriteLine($"Capturing {options.Seconds} s ({options.DiMode} DirectInput). Leave the capture window focused.");
        Console.WriteLine("CAPTURE_START");
        window.Capture(TimeSpan.FromSeconds(options.Seconds));
        Console.WriteLine("CAPTURE_END");
        window.PrintSummary();

        var outputPath = options.OutputPath ?? Path.Combine("build", "wheel-capture", $"{options.Label}.json");
        window.WriteReport(outputPath, options);
        Console.WriteLine($"report: {Path.GetFullPath(outputPath)}");
        return 0;
    }
}

internal sealed class Options
{
    public int Seconds { get; private set; } = ProgramDefaults.Seconds;
    public string Label { get; private set; } = "capture";
    public string DiMode { get; private set; } = "nonexclusive";
    public string? OutputPath { get; private set; }
    public bool Check { get; private set; }
    public bool Help { get; private set; }

    public static Options Parse(string[] args)
    {
        var o = new Options();
        for (var i = 0; i < args.Length; i++)
        {
            switch (args[i])
            {
                case "--seconds":
                    o.Seconds = int.Parse(args[++i]);
                    break;
                case "--label":
                    o.Label = args[++i];
                    break;
                case "--di":
                    o.DiMode = args[++i].ToLowerInvariant();
                    break;
                case "--out":
                    o.OutputPath = args[++i];
                    break;
                case "--check":
                    o.Check = true;
                    break;
                case "--help":
                case "-h":
                    o.Help = true;
                    break;
                default:
                    throw new ArgumentException($"unknown argument: {args[i]}");
            }
        }

        if (o.DiMode is not ("nonexclusive" or "exclusive" or "off"))
        {
            throw new ArgumentException("--di must be nonexclusive, exclusive, or off");
        }
        if (o.Seconds < 1 || o.Seconds > 60)
        {
            throw new ArgumentException("--seconds must be 1..60");
        }
        return o;
    }

    public static void PrintHelp()
    {
        Console.WriteLine("""
            wheel-capture: compare mouse wheel delivery through Raw Input, Windows messages, and DirectInput.

              --seconds N       capture length, default 5
              --label NAME      report label / default capture
              --di MODE         nonexclusive (default), exclusive, or off
              --out PATH        report JSON path (default build/wheel-capture/<label>.json)
              --check           initialize input APIs and exit without capturing
              --help            show this help
            """);
    }
}

internal static class ProgramDefaults
{
    public const int Seconds = 5;
}

internal readonly record struct CapturedEvent(
    long t_ms,
    string api,
    string? device,
    int? wheel,
    int? hwheel,
    int? dx,
    int? dy);

internal sealed partial class CaptureWindow : IDisposable
{
    private const int WM_INPUT = 0x00FF;
    private const int WM_MOUSEWHEEL = 0x020A;
    private const int WM_MOUSEHWHEEL = 0x020E;
    private const int WM_CLOSE = 0x0010;
    private const uint RID_INPUT = 0x10000003;
    private const uint RIDI_DEVICENAME = 0x20000007;
    private const uint RIDEV_INPUTSINK = 0x00000100;
    private const ushort HID_USAGE_PAGE_GENERIC = 0x01;
    private const ushort HID_USAGE_GENERIC_MOUSE = 0x02;
    private const ushort RI_MOUSE_WHEEL = 0x0400;
    private const ushort RI_MOUSE_HWHEEL = 0x0800;
    private const uint PM_REMOVE = 0x0001;
    private const uint WS_OVERLAPPED = 0x00000000;
    private const uint WS_VISIBLE = 0x10000000;
    private const uint WS_CAPTION = 0x00C00000;
    private const uint WS_SYSMENU = 0x00080000;
    private const int SW_SHOW = 5;
    private const int COLOR_WINDOW = 5;

    private const uint DI8_VERSION = 0x0800;
    private const uint DISCL_EXCLUSIVE = 0x00000001;
    private const uint DISCL_NONEXCLUSIVE = 0x00000002;
    private const uint DISCL_FOREGROUND = 0x00000004;
    private const uint DISCL_BACKGROUND = 0x00000008;
    private const uint DIMOFS_X = 0;
    private const uint DIMOFS_Y = 4;
    private const uint DIMOFS_Z = 8;

    private static readonly Guid IID_IDirectInput8W = new("BF798031-483A-4DA2-AA99-5D64ED369700");
    private static readonly Guid GUID_SysMouse = new("6F1D2B60-D5A0-11CF-BFC7-444553540000");
    private static readonly Guid GUID_XAxis = new("A36D02E0-C9F3-11CF-BFC7-444553540000");
    private static readonly Guid GUID_YAxis = new("A36D02E1-C9F3-11CF-BFC7-444553540000");
    private static readonly Guid GUID_ZAxis = new("A36D02E2-C9F3-11CF-BFC7-444553540000");
    private static readonly Guid GUID_Button = new("A36D02F0-C9F3-11CF-BFC7-444553540000");

    private const uint DIDF_RELAXIS = 0x00000002;
    private const uint DIDFT_AXIS = 0x00000003;
    private const uint DIDFT_BUTTON = 0x0000000C;
    private const uint DIDFT_ANYINSTANCE = 0x00FFFF00;
    private const uint DIDFT_OPTIONAL = 0x80000000;
    private const uint DIMOUSESTATE2_SIZE = 20;

    private static readonly WndProcDelegate WndProcCallback = StaticWndProc;
    private static CaptureWindow? _active;
    private static readonly object InstanceLock = new();

    private readonly Options _options;
    private readonly List<CapturedEvent> _events = new();
    private readonly Dictionary<IntPtr, string> _deviceNames = new();
    private readonly List<string> _notes = new();

    private IntPtr _hwnd;
    private IntPtr _hInstance;
    private IntPtr _wndClassAtom;
    private IntPtr _dinputLibrary;
    private IntPtr _dataFormatPtr;
    private readonly List<IntPtr> _allocations = new();
    private IDirectInput8W? _dinput;
    private IDirectInputDevice8W? _diMouse;
    private bool _diAcquired;
    private bool _diErrorLogged;
    private long _startTimestamp;
    private bool _capturing;
    private long _rawInputMessages;
    private long _rawMouseMessages;
    private long _rawMotionOrWheelMessages;
    private string _windowClassName = "";

    public CaptureWindow(Options options)
    {
        _options = options;
    }

    public bool Initialize()
    {
        _windowClassName = "WheelCaptureWindow_" + Environment.ProcessId;
        _hInstance = GetModuleHandleW(null);

        var wc = new WNDCLASSEXW
        {
            cbSize = (uint)Marshal.SizeOf<WNDCLASSEXW>(),
            style = 0,
            lpfnWndProc = Marshal.GetFunctionPointerForDelegate(WndProcCallback),
            cbClsExtra = 0,
            cbWndExtra = 0,
            hInstance = _hInstance,
            hIcon = IntPtr.Zero,
            hCursor = LoadCursorW(IntPtr.Zero, new IntPtr(32512)),
            hbrBackground = new IntPtr(COLOR_WINDOW + 1),
            lpszMenuName = null,
            lpszClassName = _windowClassName,
            hIconSm = IntPtr.Zero,
        };

        _wndClassAtom = RegisterClassExW(ref wc);
        if (_wndClassAtom == IntPtr.Zero)
        {
            Console.Error.WriteLine($"RegisterClassEx failed: {Marshal.GetLastWin32Error()}");
            return false;
        }

        _hwnd = CreateWindowExW(
            0,
            _windowClassName,
            "Wheel capture - keep this window focused",
            WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_VISIBLE,
            40,
            40,
            440,
            110,
            IntPtr.Zero,
            IntPtr.Zero,
            _hInstance,
            IntPtr.Zero);
        if (_hwnd == IntPtr.Zero)
        {
            Console.Error.WriteLine($"CreateWindowEx failed: {Marshal.GetLastWin32Error()}");
            return false;
        }

        lock (InstanceLock)
        {
            _active = this;
        }

        if (!RegisterMouseRawInput())
        {
            return false;
        }

        if (_options.DiMode != "off")
        {
            InitializeDirectInput();
        }

        return true;
    }

    private bool RegisterMouseRawInput()
    {
        var devices = new[]
        {
            new RAWINPUTDEVICE
            {
                usUsagePage = HID_USAGE_PAGE_GENERIC,
                usUsage = HID_USAGE_GENERIC_MOUSE,
                dwFlags = RIDEV_INPUTSINK,
                hwndTarget = _hwnd,
            },
        };
        if (!RegisterRawInputDevices(devices, (uint)devices.Length, (uint)Marshal.SizeOf<RAWINPUTDEVICE>()))
        {
            _notes.Add($"RegisterRawInputDevices failed: {Marshal.GetLastWin32Error()}");
            Console.Error.WriteLine(_notes[^1]);
            return false;
        }
        return true;
    }

    private void InitializeDirectInput()
    {
        try
        {
            var coHr = CoInitializeEx(IntPtr.Zero, 0x2);
            if (coHr >= 0)
            {
                _notes.Add($"CoInitializeEx hr=0x{coHr:X8}");
            }

            _dinputLibrary = LoadLibraryW("dinput8.dll");
            if (_dinputLibrary == IntPtr.Zero)
            {
                _notes.Add($"LoadLibrary(dinput8.dll) failed: {Marshal.GetLastWin32Error()}");
                return;
            }

            if (!BuildMouseDataFormat())
            {
                return;
            }

            var iid = IID_IDirectInput8W;
            var hr = DirectInput8Create(_hInstance, DI8_VERSION, ref iid, out _dinput, IntPtr.Zero);
            if (hr < 0 || _dinput is null)
            {
                _notes.Add($"DirectInput8Create failed: 0x{hr:X8}");
                return;
            }

            var guid = GUID_SysMouse;
            hr = _dinput.CreateDevice(ref guid, out _diMouse, IntPtr.Zero);
            if (hr < 0 || _diMouse is null)
            {
                _notes.Add($"IDirectInput8::CreateDevice failed: 0x{hr:X8}");
                return;
            }

            hr = _diMouse.SetDataFormat(_dataFormatPtr);
            if (hr < 0)
            {
                _notes.Add($"SetDataFormat failed: 0x{hr:X8}");
                _diMouse = null;
                return;
            }

            var flags = DISCL_FOREGROUND | (_options.DiMode == "exclusive" ? DISCL_EXCLUSIVE : DISCL_NONEXCLUSIVE);
            hr = _diMouse.SetCooperativeLevel(_hwnd, flags);
            if (hr < 0)
            {
                _notes.Add($"SetCooperativeLevel({_options.DiMode}) failed: 0x{hr:X8}");
                _diMouse = null;
                return;
            }

            var prop = Marshal.AllocHGlobal(20);
            _allocations.Add(prop);
            Marshal.WriteInt32(prop, 0, 20);
            Marshal.WriteInt32(prop, 4, 16);
            Marshal.WriteInt32(prop, 8, 0);
            Marshal.WriteInt32(prop, 12, 0);
            Marshal.WriteInt32(prop, 16, 256);
            hr = _diMouse.SetProperty(new IntPtr(1), prop);
            if (hr < 0)
            {
                _notes.Add($"SetProperty(DIPROP_BUFFERSIZE) failed: 0x{hr:X8}");
            }

            hr = _diMouse.Acquire();
            if (hr < 0 && hr != unchecked((int)0x8007001E))
            {
                _notes.Add($"DirectInput Acquire failed: 0x{hr:X8}");
                _diAcquired = false;
            }
            else
            {
                _diAcquired = true;
            }
        }
        catch (Exception ex)
        {
            _notes.Add("DirectInput init exception: " + ex.Message);
        }
    }

    private bool BuildMouseDataFormat()
    {
        try
        {
            var axisX = AllocGuid(GUID_XAxis);
            var axisY = AllocGuid(GUID_YAxis);
            var axisZ = AllocGuid(GUID_ZAxis);
            var button = AllocGuid(GUID_Button);

            var objects = new DIOBJECTDATAFORMAT[11];
            objects[0] = new DIOBJECTDATAFORMAT { pguid = axisX, dwOfs = 0, dwType = DIDFT_AXIS | DIDFT_ANYINSTANCE };
            objects[1] = new DIOBJECTDATAFORMAT { pguid = axisY, dwOfs = 4, dwType = DIDFT_AXIS | DIDFT_ANYINSTANCE };
            objects[2] = new DIOBJECTDATAFORMAT { pguid = axisZ, dwOfs = 8, dwType = DIDFT_OPTIONAL | DIDFT_AXIS | DIDFT_ANYINSTANCE };
            for (var i = 0; i < 8; i++)
            {
                objects[3 + i] = new DIOBJECTDATAFORMAT
                {
                    pguid = button,
                    dwOfs = (uint)(12 + i),
                    dwType = DIDFT_BUTTON | DIDFT_ANYINSTANCE | (i >= 2 ? DIDFT_OPTIONAL : 0),
                };
            }

            var objSize = Marshal.SizeOf<DIOBJECTDATAFORMAT>();
            var objectsPtr = Marshal.AllocHGlobal(objSize * objects.Length);
            _allocations.Add(objectsPtr);
            for (var i = 0; i < objects.Length; i++)
            {
                Marshal.StructureToPtr(objects[i], IntPtr.Add(objectsPtr, i * objSize), false);
            }

            var format = new DIDATAFORMAT
            {
                dwSize = (uint)Marshal.SizeOf<DIDATAFORMAT>(),
                dwObjSize = (uint)objSize,
                dwFlags = DIDF_RELAXIS,
                dwDataSize = DIMOUSESTATE2_SIZE,
                dwNumObjs = (uint)objects.Length,
                rgodf = objectsPtr,
            };
            _dataFormatPtr = Marshal.AllocHGlobal(Marshal.SizeOf<DIDATAFORMAT>());
            _allocations.Add(_dataFormatPtr);
            Marshal.StructureToPtr(format, _dataFormatPtr, false);
            return true;
        }
        catch (Exception ex)
        {
            _notes.Add("BuildMouseDataFormat failed: " + ex.Message);
            return false;
        }
    }

    private IntPtr AllocGuid(Guid guid)
    {
        var ptr = Marshal.AllocHGlobal(Marshal.SizeOf<Guid>());
        _allocations.Add(ptr);
        Marshal.StructureToPtr(guid, ptr, false);
        return ptr;
    }

    public void PrintDevices()
    {
        Console.WriteLine($"raw input: registered for mouse TLC on hwnd 0x{_hwnd.ToInt64():X}");
        Console.WriteLine(_diMouse is null
            ? "direct input: unavailable"
            : $"direct input: mouse device acquired={_diAcquired} mode={_options.DiMode}");
        foreach (var note in _notes)
        {
            Console.WriteLine("note: " + note);
        }
    }

    public void Capture(TimeSpan duration)
    {
        ShowWindow(_hwnd, SW_SHOW);
        UpdateWindow(_hwnd);
        SetForegroundWindow(_hwnd);
        SetFocus(_hwnd);
        SetWindowTextW(_hwnd, "Wheel capture - starting in 2 seconds");

        // Give the user time to put hands on the device after they click Ready.
        Pump(2000);
        SetForegroundWindow(_hwnd);
        SetWindowTextW(_hwnd, $"CAPTURING {duration.TotalSeconds:0} s - perform the action now");
        Pump(120);

        _startTimestamp = Stopwatch.GetTimestamp();
        _capturing = true;

        while (ElapsedMs(_startTimestamp) < duration.TotalMilliseconds)
        {
            Pump(20);
            PollDirectInput(ElapsedMs(_startTimestamp));
        }

        _capturing = false;
        SetWindowTextW(_hwnd, "Wheel capture - finished, you can stop");
        Pump(20);
        PollDirectInput(duration.TotalMilliseconds);
    }

    private void Pump(int milliseconds)
    {
        var until = Stopwatch.GetTimestamp() + (long)(milliseconds / 1000.0 * Stopwatch.Frequency);
        do
        {
            while (PeekMessageW(out var msg, IntPtr.Zero, 0, 0, PM_REMOVE))
            {
                TranslateMessage(ref msg);
                DispatchMessageW(ref msg);
            }
            Thread.Sleep(1);
        } while (Stopwatch.GetTimestamp() < until);
    }

    private void PollDirectInput(double elapsedMs)
    {
        if (_diMouse is null)
        {
            return;
        }

        var buffer = new DIDEVICEOBJECTDATA[128];
        while (true)
        {
            uint count = (uint)buffer.Length;
            var hr = _diMouse.GetDeviceData((uint)Marshal.SizeOf<DIDEVICEOBJECTDATA>(), buffer, ref count, 0);
            if (hr < 0)
            {
                if (hr == unchecked((int)0x8007001E) || hr == unchecked((int)0x8007000C))
                {
                    _diAcquired = false;
                    var reacquire = _diMouse.Acquire();
                    if (reacquire >= 0)
                    {
                        _diAcquired = true;
                        continue;
                    }
                }
                if (!_diErrorLogged)
                {
                    _diErrorLogged = true;
                    _notes.Add($"GetDeviceData failed: 0x{hr:X8}");
                }
                return;
            }

            for (var i = 0; i < count; i++)
            {
                var item = buffer[i];
                var value = unchecked((int)item.dwData);
                if (item.dwOfs == DIMOFS_Z && value != 0)
                {
                    Record(DirectInputClockMs(), "directinput", null, value, null, null, null);
                }
                else if (item.dwOfs == DIMOFS_X && value != 0)
                {
                    Record(DirectInputClockMs(), "directinput", null, null, null, value, null);
                }
                else if (item.dwOfs == DIMOFS_Y && value != 0)
                {
                    Record(DirectInputClockMs(), "directinput", null, null, null, null, value);
                }
            }

            if (hr == 1)
            {
                _notes.Add("DirectInput buffer overflowed during capture");
                continue;
            }
            if (count < buffer.Length)
            {
                return;
            }
        }
    }

    private double DirectInputClockMs() => _capturing ? ElapsedMs(_startTimestamp) : 0;

    private static double ElapsedMs(long startTimestamp) =>
        (Stopwatch.GetTimestamp() - startTimestamp) * 1000.0 / Stopwatch.Frequency;

    private void Record(double tMs, string api, string? device, int? wheel, int? hwheel, int? dx, int? dy)
    {
        if (!_capturing)
        {
            return;
        }
        _events.Add(new CapturedEvent((long)Math.Round(tMs), api, device, wheel, hwheel, dx, dy));
    }

    private static IntPtr StaticWndProc(IntPtr hwnd, uint msg, IntPtr wParam, IntPtr lParam)
    {
        CaptureWindow? active;
        lock (InstanceLock)
        {
            active = _active;
        }
        if (active is not null)
        {
            return active.WndProc(hwnd, msg, wParam, lParam);
        }
        return DefWindowProcW(hwnd, msg, wParam, lParam);
    }

    private IntPtr WndProc(IntPtr hwnd, uint msg, IntPtr wParam, IntPtr lParam)
    {
        switch (msg)
        {
            case WM_INPUT:
                HandleRawInput(lParam);
                break;
            case WM_MOUSEWHEEL:
                HandleWindowWheel(wParam, horizontal: false);
                break;
            case WM_MOUSEHWHEEL:
                HandleWindowWheel(wParam, horizontal: true);
                break;
            case WM_CLOSE:
                return IntPtr.Zero;
        }
        return DefWindowProcW(hwnd, msg, wParam, lParam);
    }

    private void HandleWindowWheel(IntPtr wParam, bool horizontal)
    {
        var delta = unchecked((short)(((long)wParam >> 16) & 0xFFFF));
        if (delta == 0)
        {
            return;
        }
        var t = _capturing ? ElapsedMs(_startTimestamp) : 0;
        if (horizontal)
        {
            Record(t, "winmsg", null, null, delta, null, null);
        }
        else
        {
            Record(t, "winmsg", null, delta, null, null, null);
        }
    }

    private void HandleRawInput(IntPtr hRawInput)
    {
        _rawInputMessages++;
        var size = 1024u;
        var headerSize = (uint)Marshal.SizeOf<RAWINPUTHEADER>();
        unsafe
        {
            var buffer = stackalloc byte[1024];
            var got = GetRawInputData(hRawInput, RID_INPUT, (IntPtr)buffer, ref size, headerSize);
            if (got == uint.MaxValue || size < headerSize)
            {
                return;
            }

            var header = Marshal.PtrToStructure<RAWINPUTHEADER>((IntPtr)buffer);
            if (header.dwType != 0 || size < headerSize + (uint)Marshal.SizeOf<RAWMOUSE>())
            {
                return;
            }
            _rawMouseMessages++;

            var mouse = Marshal.PtrToStructure<RAWMOUSE>((IntPtr)(buffer + headerSize));
            var wheel = (mouse.usButtonFlags & RI_MOUSE_WHEEL) != 0 ? mouse.usButtonData : (short?)null;
            var hwheel = (mouse.usButtonFlags & RI_MOUSE_HWHEEL) != 0 ? mouse.usButtonData : (short?)null;
            var dx = mouse.lLastX != 0 ? mouse.lLastX : (int?)null;
            var dy = mouse.lLastY != 0 ? mouse.lLastY : (int?)null;

            // Buttons-only raw input is not relevant here.
            if (wheel is null && hwheel is null && dx is null && dy is null)
            {
                return;
            }

            _rawMotionOrWheelMessages++;
            var device = header.hDevice != IntPtr.Zero ? GetDeviceName(header.hDevice) : "unknown";
            var t = _capturing ? ElapsedMs(_startTimestamp) : 0;
            Record(t, "rawinput", device, wheel, hwheel, dx, dy);
        }
    }

    private string GetDeviceName(IntPtr device)
    {
        if (_deviceNames.TryGetValue(device, out var cached))
        {
            return cached;
        }

        string name;
        uint size = 0;
        GetRawInputDeviceInfoW(device, RIDI_DEVICENAME, IntPtr.Zero, ref size);
        if (size == 0)
        {
            name = "unknown";
        }
        else
        {
            var buffer = new char[size + 1];
            var ok = GetRawInputDeviceInfoW(device, RIDI_DEVICENAME, buffer, ref size);
            name = ok == uint.MaxValue ? "unknown" : new string(buffer, 0, (int)Math.Min(size, (uint)buffer.Length)).TrimEnd('\0');
        }
        _deviceNames[device] = name;
        return name;
    }

    public void PrintSummary()
    {
        Console.WriteLine($"events: {_events.Count}");
        Console.WriteLine($"wm_input: messages={_rawInputMessages} mouse={_rawMouseMessages} motion_or_wheel={_rawMotionOrWheelMessages}");
        PrintWheelGroup("rawinput vertical wheel", _events.Where(e => e.api == "rawinput" && e.wheel is not null));
        PrintWheelGroup("rawinput horizontal wheel", _events.Where(e => e.api == "rawinput" && e.hwheel is not null));
        PrintWheelGroup("winmsg vertical wheel", _events.Where(e => e.api == "winmsg" && e.wheel is not null));
        PrintWheelGroup("winmsg horizontal wheel", _events.Where(e => e.api == "winmsg" && e.hwheel is not null));
        PrintWheelGroup("directinput vertical wheel", _events.Where(e => e.api == "directinput" && e.wheel is not null));

        var rawMotion = _events.Count(e => e.api == "rawinput" && (e.dx is not null || e.dy is not null));
        var diMotion = _events.Count(e => e.api == "directinput" && (e.dx is not null || e.dy is not null));
        Console.WriteLine($"motion events: rawinput={rawMotion}, directinput={diMotion}");

        foreach (var group in _events.Where(e => e.api == "rawinput" && (e.wheel is not null || e.hwheel is not null)).GroupBy(e => e.device ?? "unknown"))
        {
            Console.WriteLine($"raw device: {group.Key}");
        }
        foreach (var note in _notes)
        {
            Console.WriteLine("note: " + note);
        }
    }

    private static void PrintWheelGroup(string title, IEnumerable<CapturedEvent> events)
    {
        var list = events.ToList();
        if (list.Count == 0)
        {
            Console.WriteLine($"{title}: 0");
            return;
        }
        var values = list.Select(e => e.hwheel ?? e.wheel ?? 0).ToList();
        var shown = string.Join(",", values.Take(12));
        var suffix = values.Count > 12 ? "..." : "";
        var standard = values.Count(v => Math.Abs(v) >= 120);
        Console.WriteLine($"{title}: count={values.Count} sum={values.Sum()} ge120={standard} values=[{shown}{suffix}]");
    }

    public void WriteReport(string path, Options options)
    {
        var fullPath = Path.GetFullPath(path);
        Directory.CreateDirectory(Path.GetDirectoryName(fullPath)!);
        var document = new Dictionary<string, object?>
        {
            ["label"] = options.Label,
            ["capturedAt"] = DateTimeOffset.Now.ToString("O"),
            ["durationSeconds"] = options.Seconds,
            ["diMode"] = options.DiMode,
            ["events"] = _events,
            ["notes"] = _notes,
        };
        var json = JsonSerializer.Serialize(document, new JsonSerializerOptions
        {
            WriteIndented = true,
            PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        });
        File.WriteAllText(fullPath, json);
    }

    public void Dispose()
    {
        lock (InstanceLock)
        {
            if (ReferenceEquals(_active, this))
            {
                _active = null;
            }
        }

        if (_diMouse is not null)
        {
            if (_diAcquired)
            {
                _diMouse.Unacquire();
                _diAcquired = false;
            }
            Marshal.FinalReleaseComObject(_diMouse);
            _diMouse = null;
        }
        if (_dinput is not null)
        {
            Marshal.FinalReleaseComObject(_dinput);
            _dinput = null;
        }
        foreach (var ptr in _allocations)
        {
            Marshal.FreeHGlobal(ptr);
        }
        _allocations.Clear();
        _dataFormatPtr = IntPtr.Zero;
        if (_dinputLibrary != IntPtr.Zero)
        {
            FreeLibrary(_dinputLibrary);
            _dinputLibrary = IntPtr.Zero;
        }
        if (_hwnd != IntPtr.Zero)
        {
            DestroyWindow(_hwnd);
            _hwnd = IntPtr.Zero;
        }
        if (_wndClassAtom != IntPtr.Zero)
        {
            UnregisterClassW(_windowClassName, _hInstance);
            _wndClassAtom = IntPtr.Zero;
        }
    }

    private delegate IntPtr WndProcDelegate(IntPtr hwnd, uint msg, IntPtr wParam, IntPtr lParam);

    [StructLayout(LayoutKind.Sequential, CharSet = CharSet.Unicode)]
    private struct WNDCLASSEXW
    {
        public uint cbSize;
        public uint style;
        public IntPtr lpfnWndProc;
        public int cbClsExtra;
        public int cbWndExtra;
        public IntPtr hInstance;
        public IntPtr hIcon;
        public IntPtr hCursor;
        public IntPtr hbrBackground;
        [MarshalAs(UnmanagedType.LPWStr)]
        public string? lpszMenuName;
        [MarshalAs(UnmanagedType.LPWStr)]
        public string lpszClassName;
        public IntPtr hIconSm;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct POINT
    {
        public int x;
        public int y;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct MSG
    {
        public IntPtr hwnd;
        public uint message;
        public UIntPtr wParam;
        public IntPtr lParam;
        public uint time;
        public POINT pt;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct RAWINPUTDEVICE
    {
        public ushort usUsagePage;
        public ushort usUsage;
        public uint dwFlags;
        public IntPtr hwndTarget;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct RAWINPUTHEADER
    {
        public uint dwType;
        public uint dwSize;
        public IntPtr hDevice;
        public IntPtr wParam;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct RAWMOUSE
    {
        public ushort usFlags;
        public ushort _padding;
        public ushort usButtonFlags;
        public short usButtonData;
        public uint ulRawButtons;
        public int lLastX;
        public int lLastY;
        public uint ulExtraInformation;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct DIDEVICEOBJECTDATA
    {
        public uint dwOfs;
        public uint dwData;
        public uint dwTimeStamp;
        public uint dwSequence;
        public UIntPtr uAppData;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct DIOBJECTDATAFORMAT
    {
        public IntPtr pguid;
        public uint dwOfs;
        public uint dwType;
        public uint dwFlags;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct DIDATAFORMAT
    {
        public uint dwSize;
        public uint dwObjSize;
        public uint dwFlags;
        public uint dwDataSize;
        public uint dwNumObjs;
        public IntPtr rgodf;
    }

    [ComImport]
    [Guid("BF798031-483A-4DA2-AA99-5D64ED369700")]
    [InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
    private interface IDirectInput8W
    {
        [PreserveSig]
        int CreateDevice(ref Guid rguid, [MarshalAs(UnmanagedType.Interface)] out IDirectInputDevice8W? device, IntPtr pUnkOuter);
    }

    [ComImport]
    [Guid("54D41081-DC15-4833-A41B-748F73A38179")]
    [InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
    private interface IDirectInputDevice8W
    {
        // Methods up to SetCooperativeLevel must stay in the exact vtable order.
        [PreserveSig]
        int GetCapabilities(IntPtr lpDiDevCaps);

        [PreserveSig]
        int EnumObjects(IntPtr callback, IntPtr pvRef, uint flags);

        [PreserveSig]
        int GetProperty(IntPtr rguidProp, IntPtr pdiph);

        [PreserveSig]
        int SetProperty(IntPtr rguidProp, IntPtr pdiph);

        [PreserveSig]
        int Acquire();

        [PreserveSig]
        int Unacquire();

        [PreserveSig]
        int GetDeviceState(uint cbData, IntPtr lpvData);

        [PreserveSig]
        int GetDeviceData(uint cbObjectData,
                          [Out, MarshalAs(UnmanagedType.LPArray)] DIDEVICEOBJECTDATA[] rgdod,
                          ref uint pdwInOut,
                          uint dwFlags);

        [PreserveSig]
        int SetDataFormat(IntPtr lpdf);

        [PreserveSig]
        int SetEventNotification(IntPtr hEvent);

        [PreserveSig]
        int SetCooperativeLevel(IntPtr hwnd, uint dwFlags);
    }

    [DllImport("ole32.dll")]
    private static extern int CoInitializeEx(IntPtr pvReserved, uint dwCoInit);

    [DllImport("dinput8.dll", CharSet = CharSet.Unicode)]
    private static extern int DirectInput8Create(
        IntPtr hinst,
        uint dwVersion,
        ref Guid riidltf,
        [MarshalAs(UnmanagedType.Interface)] out IDirectInput8W? ppvOut,
        IntPtr punkOuter);

    [DllImport("user32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern ushort RegisterClassExW(ref WNDCLASSEXW lpwcx);

    [DllImport("user32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern bool UnregisterClassW(string lpClassName, IntPtr hInstance);

    [DllImport("user32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern IntPtr CreateWindowExW(
        uint dwExStyle,
        string lpClassName,
        string lpWindowName,
        uint dwStyle,
        int x,
        int y,
        int nWidth,
        int nHeight,
        IntPtr hWndParent,
        IntPtr hMenu,
        IntPtr hInstance,
        IntPtr lpParam);

    [DllImport("user32.dll")]
    private static extern bool ShowWindow(IntPtr hWnd, int nCmdShow);

    [DllImport("user32.dll")]
    private static extern bool UpdateWindow(IntPtr hWnd);

    [DllImport("user32.dll")]
    private static extern bool SetForegroundWindow(IntPtr hWnd);

    [DllImport("user32.dll", CharSet = CharSet.Unicode)]
    private static extern bool SetWindowTextW(IntPtr hWnd, string lpString);

    [DllImport("user32.dll")]
    private static extern IntPtr SetFocus(IntPtr hWnd);

    [DllImport("user32.dll")]
    private static extern bool DestroyWindow(IntPtr hWnd);

    [DllImport("user32.dll", CharSet = CharSet.Unicode)]
    private static extern IntPtr DefWindowProcW(IntPtr hWnd, uint msg, IntPtr wParam, IntPtr lParam);

    [DllImport("user32.dll", CharSet = CharSet.Unicode)]
    private static extern bool PeekMessageW(out MSG lpMsg, IntPtr hWnd, uint wMsgFilterMin, uint wMsgFilterMax, uint wRemoveMsg);

    [DllImport("user32.dll")]
    private static extern bool TranslateMessage(ref MSG lpMsg);

    [DllImport("user32.dll", CharSet = CharSet.Unicode)]
    private static extern IntPtr DispatchMessageW(ref MSG lpMsg);

    [DllImport("user32.dll")]
    private static extern IntPtr LoadCursorW(IntPtr hInstance, IntPtr lpCursorName);

    [DllImport("user32.dll", SetLastError = true)]
    private static extern bool RegisterRawInputDevices(RAWINPUTDEVICE[] pRawInputDevices, uint uiNumDevices, uint cbSize);

    [DllImport("user32.dll", SetLastError = true)]
    private static extern uint GetRawInputData(IntPtr hRawInput, uint uiCommand, IntPtr pData, ref uint pcbSize, uint cbSizeHeader);

    [DllImport("user32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern uint GetRawInputDeviceInfoW(IntPtr hDevice, uint uiCommand, IntPtr pData, ref uint pcbSize);

    [DllImport("user32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern uint GetRawInputDeviceInfoW(IntPtr hDevice, uint uiCommand, [Out] char[] pData, ref uint pcbSize);

    [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern IntPtr GetModuleHandleW(string? lpModuleName);

    [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern IntPtr LoadLibraryW(string lpLibFileName);

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool FreeLibrary(IntPtr hLibModule);

}
