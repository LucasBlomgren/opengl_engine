#pragma once
#include <chrono>
#include <unordered_map>
#include <string>

// Structure to hold GPU timing results
struct GpuTimers {
   double shadowMs = 0.0;
   double mainMs = 0.0;
   double debugMs = 0.0;

   double totalMs() const { return shadowMs + mainMs + debugMs; }
};

// Class to manage frame-based timing measurements
struct TimerEntry {
   std::string name;
   float currentMs = 0.0f;
   float lastMs = 0.0f;
};

class FrameTimers {
public:
   static double now();
   void beginFrame();
   void endFrame();
   void submit(const std::string& name, float ms);
   void submitElapsed(const std::string& name, double start);

   const std::vector<TimerEntry>& getTimers() const {
      return timers;
   }

private:
   using Clock = std::chrono::steady_clock;
   Clock::time_point frameStart;

   std::vector<TimerEntry> timers;
};

// RAII class for scoped timing measurements 
class ScopedTimer {
public:
   ScopedTimer(FrameTimers& ft, const char* name);
   ~ScopedTimer();

private:
   FrameTimers& timers;
   const char* name;
   std::chrono::high_resolution_clock::time_point start;
};