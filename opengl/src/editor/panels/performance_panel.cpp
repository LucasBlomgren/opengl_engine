#include <algorithm>
#include <vector>

#include "core/timer.h"
#include "performance_panel.h"
#include "editor/panel.h"
#include "imgui.h"

void Editor::PerformancePanel::OnImGuiRender(const PanelContext& ctx) {
   drawPerformance(ctx);
   drawPhysicsStats(ctx);
}

void Editor::PerformancePanel::drawPhysicsStats(const PanelContext& ctx) {
   if (ImGui::Begin("Physics Stats", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
      ImGui::Text("Objects:      %zu", ctx.amountObjects);
      ImGui::Text("Colliders:    %zu", ctx.amountColliders);
      ImGui::Text("Terrain tris: %zu", ctx.amountTerrainTris);

      ImGui::Separator();

      ImGui::Text("Awake:        %zu", ctx.amountAwakeObjects);
      ImGui::Text("Asleep:       %zu", ctx.amountAsleepObjects);

      ImGui::Separator();

      ImGui::Text("Contacts:     %zu", ctx.amountContacts);
      ImGui::Text("Speculative:  %zu", ctx.amountSpeculativeContacts);
   }
   ImGui::End();
}

void Editor::PerformancePanel::drawPerformance(const PanelContext& ctx) {
   static std::vector<TimerEntry> timers;
   static std::vector<float> accumulatedMs;

   static float updateTimer = 0.0f;
   static int frameCount = 0;
   static float fps = 0.0f;

   const auto& currentTimers = ctx.frameTimers->getTimers();

   accumulatedMs.resize(currentTimers.size(), 0.0f);

   // Accumulate measurements
   for (size_t i = 0; i < currentTimers.size(); ++i) {
      accumulatedMs[i] += currentTimers[i].lastMs;
   }

   frameCount++;
   updateTimer += ctx.deltaTime;

   // Update displayed measurements at 4 Hz
   if (updateTimer >= 0.25f) {
      fps = ImGui::GetIO().Framerate;
      timers = currentTimers;

      for (size_t i = 0; i < timers.size(); ++i) {
         timers[i].lastMs = accumulatedMs[i] / frameCount;
         accumulatedMs[i] = 0.0f;
      }

      frameCount = 0;
      updateTimer = 0.0f;
   }

   // Bar scale
   float maxMs = 0.001f;

   for (const TimerEntry& timer : timers) {
      maxMs = std::max(maxMs, timer.lastMs);
   }

   // Identify physics sub-timers
   auto isPhysicsSubTimer = [](const TimerEntry& timer) {
      return timer.name.compare(0, 8, "Physics/") == 0;
      };

   // Draw timer row
   auto drawTimer = [&](const TimerEntry& timer, const char* name) {
      ImGui::TableNextRow();

      ImGui::TableNextColumn();
      ImGui::TextUnformatted(name);

      ImGui::TableNextColumn();
      ImGui::Text("%.2f ms", timer.lastMs);

      ImGui::TableNextColumn();
      ImGui::ProgressBar(
         std::clamp(timer.lastMs / maxMs, 0.0f, 1.0f),
         ImVec2(-1.0f, 12.0f),
         ""
      );
      };

   // Performance window
   if (ImGui::Begin("Performance")) {
      ImGui::Text("FPS: %.0f", fps);
      ImGui::Separator();
      ImGui::Spacing();

      if (ImGui::BeginTable("Timers", 3)) {
         ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_WidthFixed, 140.0f);
         ImGui::TableSetupColumn("Time", ImGuiTableColumnFlags_WidthFixed, 70.0f);
         ImGui::TableSetupColumn("Bar", ImGuiTableColumnFlags_WidthStretch);

         // General timers
         for (const TimerEntry& timer : timers) {
            if (timer.name != "Physics" && !isPhysicsSubTimer(timer)) {
               drawTimer(timer, timer.name.c_str());
            }
         }

         // Empty row
         ImGui::TableNextRow(ImGuiTableRowFlags_None, 10.0f);

         // Physics total
         for (const TimerEntry& timer : timers) {
            if (timer.name == "Physics") {
               drawTimer(timer, timer.name.c_str());
               break;
            }
         }

         // Physics sub-timers
         for (const TimerEntry& timer : timers) {
            if (isPhysicsSubTimer(timer)) {
               drawTimer(timer, timer.name.c_str() + 8);
            }
         }

         ImGui::EndTable();
      }
   }

   ImGui::End();
}