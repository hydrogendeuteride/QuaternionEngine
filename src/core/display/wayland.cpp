#include "monitor.h"

#include <SDL_syswm.h>
#include <string_view>

#if defined(VKR_WAYLAND_COLOR) && defined(SDL_VIDEO_DRIVER_WAYLAND)
#include "color-v1.h"
#include <unistd.h>
#endif

namespace render_output
{
    namespace
    {
        bool kde_wayland()
        {
            const char *driver = SDL_GetCurrentVideoDriver();
            const char *desktop = SDL_getenv("XDG_CURRENT_DESKTOP");
            if (!driver || std::string_view(driver) != "wayland" || !desktop) return false;
            std::string_view names(desktop);
            while (!names.empty())
            {
                const auto end = names.find(':');
                if (names.substr(0, end) == "KDE") return true;
                if (end == names.npos) break;
                names.remove_prefix(end + 1);
            }
            return false;
        }

        // KWin maps linear 1.0 and PQ 203 nits to the same reference white.
        struct Desktop : MonitorProbe
        {
            Monitor current{.sc_rgb_scale = kde_wayland() ? 80.f / 203.f : 1.f};
            Monitor poll() override { return current; }
        };

#if defined(VKR_WAYLAND_COLOR) && defined(SDL_VIDEO_DRIVER_WAYLAND)
        using Feedback = wp_color_management_surface_feedback_v1;
        using Description = wp_image_description_v1;
        using Info = wp_image_description_info_v1;

        struct SurfaceMonitor final : Desktop
        {
            wl_display *display;
            wl_event_queue *queue;
            wp_color_manager_v1 *manager = nullptr;
            Feedback *feedback = nullptr;
            Description *description = nullptr;
            Info *info = nullptr;
            uint32_t transfer = 0, maximum = 0, target = 0, reference = 0;
            bool changed = false;

            SurfaceMonitor(wl_display *connection, wl_surface *surface)
                : display(connection), queue(wl_display_create_queue(connection))
            {
                // Only listen for preferred color changes. Vulkan WSI owns the
                // color-management surface and SDL owns the default event queue.
                if (!queue) return;
                auto *wrapper = static_cast<wl_display *>(wl_proxy_create_wrapper(display));
                if (!wrapper) return;
                wl_proxy_set_queue(reinterpret_cast<wl_proxy *>(wrapper), queue);
                auto *registry = wl_display_get_registry(wrapper);
                wl_proxy_wrapper_destroy(wrapper);
                static constexpr wl_registry_listener registry_events{
                    [](void *self, wl_registry *reg, uint32_t name, const char *interface, uint32_t) {
                        if (std::string_view(interface) != wp_color_manager_v1_interface.name) return;
                        // Bind version 1 so older desktops and protocol headers work too.
                        static_cast<SurfaceMonitor *>(self)->manager = static_cast<wp_color_manager_v1 *>(
                            wl_registry_bind(reg, name, &wp_color_manager_v1_interface, 1));
                    },
                    [](void *, wl_registry *, uint32_t) {}
                };
                wl_registry_add_listener(registry, &registry_events, this);
                wl_display_roundtrip_queue(display, queue);
                wl_registry_destroy(registry);
                if (!manager) return;

                feedback = wp_color_manager_v1_get_surface_feedback(manager, surface);
                static constexpr wp_color_management_surface_feedback_v1_listener events{
                    .preferred_changed = [](void *self, Feedback *, uint32_t) {
                        static_cast<SurfaceMonitor *>(self)->changed = true;
                    }
                };
                wp_color_management_surface_feedback_v1_add_listener(feedback, &events, this);
                request();
                // Initial ready + info.done before the first swapchain. Later updates
                // are asynchronous, using the events already read by SDL.
                wl_display_roundtrip_queue(display, queue);
                wl_display_roundtrip_queue(display, queue);
            }

            ~SurfaceMonitor() override
            {
                if (info) wp_image_description_info_v1_destroy(info);
                if (description) wp_image_description_v1_destroy(description);
                if (feedback) wp_color_management_surface_feedback_v1_destroy(feedback);
                if (manager) wp_color_manager_v1_destroy(manager);
                if (queue) wl_event_queue_destroy(queue);
            }

            Monitor poll() override
            {
                if (feedback)
                {
                    wl_display_dispatch_queue_pending(display, queue);
                    if (changed && !description && !info) request();
                }
                return current;
            }

            void request()
            {
                changed = false;
                transfer = maximum = target = reference = 0;
                description = wp_color_management_surface_feedback_v1_get_preferred(feedback);
                static constexpr wp_image_description_v1_listener events{
                    .failed = [](void *self, Description *desc, uint32_t, const char *) {
                        auto &probe = *static_cast<SurfaceMonitor *>(self);
                        wp_image_description_v1_destroy(desc);
                        probe.description = nullptr;
                        probe.complete();
                    },
                    .ready = [](void *self, Description *desc, uint32_t) {
                        auto &probe = *static_cast<SurfaceMonitor *>(self);
                        probe.info = wp_image_description_v1_get_information(desc);
                        wp_image_description_info_v1_add_listener(probe.info, &info_events, self);
                        wp_image_description_v1_destroy(desc);
                        probe.description = nullptr;
                    }
                };
                wp_image_description_v1_add_listener(description, &events, this);
            }

            void complete()
            {
                // KWin can advertise gamma 2.2 for both HDR and SDR. Headroom
                // above reference white is significant even with that curve.
                const uint32_t peak = target ? target : maximum;
                current.hdr = transfer == WP_COLOR_MANAGER_V1_TRANSFER_FUNCTION_ST2084_PQ ||
                              transfer == WP_COLOR_MANAGER_V1_TRANSFER_FUNCTION_HLG ||
                              (reference && peak > reference);
                current.peak = current.hdr && peak >= 80 && peak <= 10000 ? float(peak) : 0.f;
                current.sdr_white = current.hdr ? float(reference) : 0.f;
            }

            static const wp_image_description_info_v1_listener info_events;
        };

        const wp_image_description_info_v1_listener SurfaceMonitor::info_events{
            .done = [](void *self, Info *obj) {
                auto &probe = *static_cast<SurfaceMonitor *>(self);
                wp_image_description_info_v1_destroy(obj);
                probe.info = nullptr;
                probe.complete();
            },
            .icc_file = [](void *, Info *, int32_t fd, uint32_t) { close(fd); },
            .primaries = [](void *, Info *, auto...) {},
            .primaries_named = [](void *, Info *, uint32_t) {},
            .tf_power = [](void *, Info *, uint32_t) {},
            .tf_named = [](void *self, Info *, uint32_t tf) {
                static_cast<SurfaceMonitor *>(self)->transfer = tf;
            },
            .luminances = [](void *self, Info *, uint32_t, uint32_t max, uint32_t white) {
                auto &probe = *static_cast<SurfaceMonitor *>(self);
                probe.maximum = max;
                probe.reference = white;
            },
            .target_primaries = [](void *, Info *, auto...) {},
            .target_luminance = [](void *self, Info *, uint32_t, uint32_t max) {
                static_cast<SurfaceMonitor *>(self)->target = max;
            },
            .target_max_cll = [](void *, Info *, uint32_t) {},
            .target_max_fall = [](void *, Info *, uint32_t) {}
        };
#endif
    }

    std::unique_ptr<MonitorProbe> watch_monitor(SDL_Window *window)
    {
#if defined(VKR_WAYLAND_COLOR) && defined(SDL_VIDEO_DRIVER_WAYLAND)
        SDL_SysWMinfo wm{};
        SDL_VERSION(&wm.version);
        if (SDL_GetWindowWMInfo(window, &wm) && wm.subsystem == SDL_SYSWM_WAYLAND &&
            wm.info.wl.display && wm.info.wl.surface)
            return std::make_unique<SurfaceMonitor>(wm.info.wl.display, wm.info.wl.surface);
#endif
        return std::make_unique<Desktop>();
    }
}
