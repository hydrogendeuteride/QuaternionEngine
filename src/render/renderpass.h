#pragma once
#include <core/types.h>
#include <vector>
#include <memory>
#include <functional>

class EngineContext;
class ImGuiPass;
class RenderGraph;
struct RGImageHandle;

class IRenderPass
{
public:
    virtual ~IRenderPass() = default;

    virtual void init(EngineContext *context) = 0;

    // Queue textures before the render graph snapshots pending uploads.
    virtual void preload_textures() {}

    virtual void cleanup() = 0;

    virtual void execute(VkCommandBuffer cmd) = 0;

    virtual const char *getName() const = 0;
};

class RenderPassManager
{
public:
    void init(EngineContext *context);

    void cleanup();
    void preload_textures();

#if VKR_MESH
    RGImageHandle register_mesh(RenderGraph &graph, RGImageHandle color, RGImageHandle depth);
    void emit_debug_draw();
    RGImageHandle register_overlays(RenderGraph &graph, RGImageHandle color, RGImageHandle depth);
#endif

    void addPass(std::unique_ptr<IRenderPass> pass);

    void setImGuiPass(std::unique_ptr<IRenderPass> imguiPass);

    ImGuiPass *getImGuiPass();

    template<typename T>
    T *getPass()
    {
        for (auto &pass: _passes)
        {
            if (T *typedPass = dynamic_cast<T *>(pass.get()))
            {
                return typedPass;
            }
        }
        return nullptr;
    }

private:
    template<typename T>
    void init_pass()
    {
        auto pass = std::make_unique<T>();
        pass->init(_context);
        addPass(std::move(pass));
    }

#if VKR_MESH
    void init_mesh();
#endif
    EngineContext *_context = nullptr;
    std::vector<std::unique_ptr<IRenderPass> > _passes;
    std::unique_ptr<IRenderPass> _imguiPass = nullptr;
};
