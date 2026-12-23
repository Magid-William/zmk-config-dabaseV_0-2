# wheel-capture

A tiny Windows harness for comparing how mouse-wheel input reaches the host
through the same APIs a game uses:

- Raw Input (mouse TLC, `RIDEV_INPUTSINK`)
- Windows messages (`WM_MOUSEWHEEL` / `WM_MOUSEHWHEEL`)
- DirectInput (buffered mouse, `DIMOFS_Z`)

DirectInput acquisition blocks Raw Input delivery in the same process, so run
Raw Input + Windows messages with `--di off`, and DirectInput with
`--di nonexclusive`.

## Run

```
dotnet build tools/wheel-capture/WheelCapture.csproj -c Release
dotnet run --project tools/wheel-capture/WheelCapture.csproj -c Release -- --seconds 5 --di off --label zmk-gaming-raw
dotnet run --project tools/wheel-capture/WheelCapture.csproj -c Release -- --seconds 5 --di nonexclusive --label zmk-gaming-di
```

`--check` initializes the harness without capturing. `--di exclusive` tests
DirectInput in exclusive mode. Reports go to `build/wheel-capture/<label>.json`.

The window counts down for 2 seconds, changes its title to `CAPTURING 5 s`,
then finishes. Keep it focused and leave other pointing devices idle.
