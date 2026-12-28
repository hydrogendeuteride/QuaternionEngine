#include "renderpass.h"
#include <core/context.h>

#include "passes/background.h"
#include "passes/imgui_pass.h"
#include "passes/fxaa.h"
#include "passes/tonemap.h"
#include "passes/auto_exposure.h"

void RenderPassManager::init(EngineContext *context)
{
    _context = context;
    init_pass<BackgroundPass>();
#if VKR_MESH
    if (context->renderer.mesh) init_mesh();
#endif
    init_pass<FxaaPass>();
    init_pass<AutoExposurePass>();
    init_pass<TonemapPass>();
}

void RenderPassManager::preload_textures()
{
    for (auto &pass : _passes)
    {
        pass->preload_textures();
    }
}

void RenderPassManager::cleanup()
{
    for (auto &pass: _passes)
    {
        pass->cleanup();
    }
    if (_imguiPass)
    {
        _imguiPass->cleanup();
    }
    Logger::info("RenderPassManager::cleanup()");
    _passes.clear();
    _imguiPass.reset();
}

void RenderPassManager::addPass(std::unique_ptr<IRenderPass> pass)
{
    _passes.push_back(std::move(pass));
}

void RenderPassManager::setImGuiPass(std::unique_ptr<IRenderPass> imguiPass)
{
    _imguiPass = std::move(imguiPass);
    if (_imguiPass)
    {
        _imguiPass->init(_context);
    }
}

ImGuiPass *RenderPassManager::getImGuiPass()
{
    if (!_imguiPass) return nullptr;
    return dynamic_cast<ImGuiPass *>(_imguiPass.get());
}
