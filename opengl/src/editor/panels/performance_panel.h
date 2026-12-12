#pragma once
#include "editor/panel.h"

class GameObject;
class ImGuiManager;
class EngineState;
class Renderer;
class SceneBuilder;
class SkyboxManager;
class MeshManager;
class TextureManager;
class FrameTimers;
struct GpuTimers;

namespace Editor 
{
class PerformancePanel : public Editor::IPanel {
public:
   virtual const char* GetName() const override {
      return "Performance";
   }

   virtual void OnImGuiRender(const PanelContext& ctx) override;

private:
   void drawPerformance(const PanelContext& ctx);
   void drawPhysicsStats(const PanelContext& ctx);
};

}