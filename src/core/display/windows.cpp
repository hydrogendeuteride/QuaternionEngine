#include "monitor.h"

#include <SDL_syswm.h>
#include <dxgi1_6.h>
#include <wrl/client.h>
#include <cwchar>
#include <vector>

namespace render_output
{
    namespace
    {
        using Microsoft::WRL::ComPtr;

        float sdr_white(const wchar_t *device)
        {
            // DXGI names the GDI source. The user's SDR white is on the target.
            for (int attempt = 0; attempt < 3; ++attempt)
            {
                UINT32 paths = 0, modes = 0;
                if (GetDisplayConfigBufferSizes(QDC_ONLY_ACTIVE_PATHS, &paths, &modes) != ERROR_SUCCESS)
                    break;
                std::vector<DISPLAYCONFIG_PATH_INFO> path(paths);
                std::vector<DISPLAYCONFIG_MODE_INFO> mode(modes);
                const LONG status = QueryDisplayConfig(QDC_ONLY_ACTIVE_PATHS, &paths, path.data(),
                                                       &modes, mode.data(), nullptr);
                if (status == ERROR_INSUFFICIENT_BUFFER) continue;
                if (status != ERROR_SUCCESS) break;
                for (UINT32 i = 0; i < paths; ++i)
                {
                    const auto &source = path[i].sourceInfo;
                    DISPLAYCONFIG_SOURCE_DEVICE_NAME name{};
                    name.header = {DISPLAYCONFIG_DEVICE_INFO_GET_SOURCE_NAME, sizeof(name), source.adapterId, source.id};
                    if (DisplayConfigGetDeviceInfo(&name.header) != ERROR_SUCCESS ||
                        _wcsicmp(name.viewGdiDeviceName, device) != 0) continue;

                    const auto &target = path[i].targetInfo;
                    DISPLAYCONFIG_SDR_WHITE_LEVEL level{};
                    level.header = {DISPLAYCONFIG_DEVICE_INFO_GET_SDR_WHITE_LEVEL, sizeof(level),
                                    target.adapterId, target.id};
                    if (DisplayConfigGetDeviceInfo(&level.header) == ERROR_SUCCESS)
                        return level.SDRWhiteLevel * (80.f / 1000.f);
                }
                break;
            }
            return 0.f;
        }

        Monitor read_monitor(IDXGIFactory1 *factory, HMONITOR monitor)
        {
            // The display may be wired to a different GPU than the Vulkan device.
            for (UINT i = 0;; ++i)
            {
                ComPtr<IDXGIAdapter1> adapter;
                if (FAILED(factory->EnumAdapters1(i, &adapter))) return {};
                for (UINT j = 0;; ++j)
                {
                    ComPtr<IDXGIOutput> output;
                    if (FAILED(adapter->EnumOutputs(j, &output))) break;
                    DXGI_OUTPUT_DESC1 desc{};
                    ComPtr<IDXGIOutput6> modern;
                    if (FAILED(output.As(&modern)) || FAILED(modern->GetDesc1(&desc)) ||
                        !desc.AttachedToDesktop || desc.Monitor != monitor) continue;

                    if (desc.ColorSpace != DXGI_COLOR_SPACE_RGB_FULL_G2084_NONE_P2020) return {};
                    return {true, desc.MaxLuminance, sdr_white(desc.DeviceName)};
                }
            }
        }

        struct WindowsMonitor final : MonitorProbe
        {
            HWND window;
            HMONITOR previous = nullptr;
            ComPtr<IDXGIFactory1> factory;
            Monitor current{};
            ULONGLONG next_check = 0;

            explicit WindowsMonitor(HWND hwnd) : window(hwnd) {}

            Monitor poll() override
            {
                const auto now = GetTickCount64();
                if (now < next_check) return current;
                next_check = now + 250;
                const HMONITOR monitor = MonitorFromWindow(window, MONITOR_DEFAULTTONEAREST);
                const bool stale = !factory || !factory->IsCurrent();
                if (stale)
                {
                    factory.Reset();
                    if (FAILED(CreateDXGIFactory1(IID_PPV_ARGS(&factory)))) return current = {};
                }
                // Re-enumerate only when DXGI invalidates the factory or the
                // window moves. QueryDisplayConfig is expensive on hybrid GPUs.
                if (stale || previous != monitor)
                    current = read_monitor(factory.Get(), monitor);
                previous = monitor;
                return current;
            }
        };
    }

    std::unique_ptr<MonitorProbe> watch_monitor(SDL_Window *window)
    {
        SDL_SysWMinfo wm{};
        SDL_VERSION(&wm.version);
        if (!SDL_GetWindowWMInfo(window, &wm) || wm.subsystem != SDL_SYSWM_WINDOWS) return {};
        return std::make_unique<WindowsMonitor>(wm.info.win.window);
    }
}
