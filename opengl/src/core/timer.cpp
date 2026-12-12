#include "pch.h"

#include "timer.h"

double FrameTimers::now() {
   return glfwGetTime() * 1000.0;
}

// FrameTimers implementation
void FrameTimers::beginFrame() {
   frameStart = Clock::now();

   for (TimerEntry& timer : timers) {
      timer.currentMs = 0.0f;
   }
}

// Measure and submit the frame time
void FrameTimers::endFrame() {
   float ms = std::chrono::duration<float, std::milli>(
      Clock::now() - frameStart
   ).count();

   submit("Frame", ms);

   for (TimerEntry& timer : timers) {
      timer.lastMs = timer.currentMs;
   }
}

// Submit a timing measurement for a named timer
void FrameTimers::submit(const std::string& name, float ms) {
   for (TimerEntry& timer : timers) {
      if (timer.name == name) {
         timer.currentMs += ms;
         return;
      }
   }

   timers.push_back({ name, ms, 0.0f });
}

void FrameTimers::submitElapsed(const std::string& name, double start) {
   float ms = static_cast<float>(glfwGetTime() * 1000.0 - start);
   submit(name, ms);
}

// ScopedTimer implementation
ScopedTimer::ScopedTimer(FrameTimers& ft, const char* n)
   : timers(ft), name(n), start(std::chrono::high_resolution_clock::now()) {}

// On destruction, measure elapsed time and submit to FrameTimers
ScopedTimer::~ScopedTimer() {
   auto end = std::chrono::high_resolution_clock::now();
   float ms = std::chrono::duration<float, std::milli>(end - start).count();
   timers.submit(name, ms);
}