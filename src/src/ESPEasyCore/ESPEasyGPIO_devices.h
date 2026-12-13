#pragma once

#include "ESPEasyGPIO.h"
#include "../../_Plugin_Helper.h"
#include "../Helpers/I2C_access.h"
#include "../Helpers/ESPEasy_time_calc.h"
#include "ESPEasyGPIO_pins.h"
#include <array>
#include <list>
#include <map>
#include <vector>

using PinNamesMap = std::map<uint8_t, String>;
extern PinNamesMap pinNames;

void log(String text);
bool MCP_Pin_Enabled(uint16_t port);
int8_t MCP_Get_Latest(uint16_t port);
bool MCP_Is_Valid(uint8_t port);

struct OutputType
{
  OutputType(String name, uint8_t pin) :
    name(name),
    pin(pin)
  {
    if (MCP_Pin_Enabled(pin))
      pinNames[pin] = name;
  }

  // The shared GPIO_MCP_Write discards the register write results.
  bool Write_Pin(bool high)
  {
    if (!MCP_Pin_Enabled(pin))
      return false;

    const uint8_t address = 0x20 + (pin - 1) / 16;
    const uint8_t bank = ((pin - 1) / 8) % 2;
    const uint8_t directionReg = MCP23017_IODIRA + bank;
    const uint8_t latchReg = 0x14 + bank; // OLATA / OLATB
    const uint8_t mask = 1u << ((pin - 1) % 8);
    uint8_t direction, latch;

    // Set the output latch before enabling a pin previously configured as input.
    if (GPIO_MCP_ReadRegister(address, directionReg, &direction) &&
        GPIO_MCP_ReadRegister(address, latchReg, &latch) &&
        I2C_write8_reg(address, latchReg, high ? latch | mask : latch & ~mask) &&
        (!(direction & mask) || I2C_write8_reg(address, directionReg, direction & ~mask)))
      return true;

    addLogMove(LOG_LEVEL_ERROR, strformat(F("MCP23017: write failed on pin %u, state %d"), pin, high));
    return false;
  }

  bool Pulse_Milliseconds(int duration_ms)
  {
    if (!Write(1))
      return false;

    Scheduler.setGPIOTimer(duration_ms, PLUGIN_MCP, pin, 0);
    return true;
  }

  bool Write(int8_t state)
  {
    if (!Write_Pin(state))
      return false;

    // Keep an existing automatic stop if the new command failed.
    Scheduler.clearGPIOTimer(PLUGIN_MCP, pin);
    return true;
  }

  bool Write(int8_t state, int delay_seconds)
  {
    if (!MCP_Pin_Enabled(pin))
      return false;
    if(delay_seconds > 0)
    {
      Scheduler.setGPIOTimer(delay_seconds * 1000, PLUGIN_MCP, pin, state);
      return true;
    }
    else
    {
      return Write(state);
    }
  }

  int8_t Read() const
  {
    if (!MCP_Pin_Enabled(pin))
      return -1;
    const int8_t state = GPIO_MCP_Read(pin);
    if (state < 0)
      addLogMove(LOG_LEVEL_ERROR, strformat(F("MCP23017: output read failed on pin %u"), pin));
    return state;
  }

  void Toggle()
  {
    const int8_t state = Read();
    if (state >= 0)
      Write(!state);
  }

  String name;
  uint8_t pin;
};

// Keep the blink independent of the door timeout. A new light command
// supersedes the blink, and an expiring shutoff always takes priority.
struct BlinkingLight : OutputType
{
  using OutputType::OutputType;

  bool Write(int8_t state)
  {
    if (!OutputType::Write(state))
      return false;
    blinking = false;
    offPending = false;
    return true;
  }

  void Write(int8_t state, int delaySeconds)
  {
    if (!MCP_Pin_Enabled(pin))
      return;
    if (state || delaySeconds <= 0)
    {
      Write(state);
      return;
    }
    offAt = millis() + delaySeconds * 1000UL;
    offPending = true;
  }

  void Toggle()
  {
    const int8_t state = blinking ? restore : Read();
    if (state >= 0)
      Write(!state);
  }

  void Blink(int duration_ms = 300)
  {
    if (!blinking)
    {
      const int8_t state = Read();
      if (state < 0 || !Write_Pin(!state))
        return;
      restore = state;
      blinking = true;
    }
    restoreAt = millis() + duration_ms;
  }

  void update()
  {
    if (offPending && timeOutReached(offAt))
      Write(0);
    else if (blinking && timeOutReached(restoreAt) && Write_Pin(restore))
      blinking = false;
  }

private:
  bool blinking = false;
  bool restore = false;
  bool offPending = false;
  unsigned long restoreAt = 0;
  unsigned long offAt = 0;
};

struct InputType;
extern std::vector<InputType*> inputs;

struct InputType
{
  InputType(String name, uint8_t pin) :
    name(name),
    pin(pin)
  {
    if (MCP_Pin_Enabled(pin))
    {
      pinNames[pin] = name;
      inputs.push_back(this);
    }
  }

  bool Is_Stable()  const { return matchingSamples == MCP_Debounce_Samples; }
  bool Is_High()    const { return Is_Stable() && confirmed == 1; }
  bool Is_Low()     const { return Is_Stable() && confirmed == 0; }
  bool Gets_High()  const { return changed && confirmed == 1; }
  bool Gets_Low()   const { return changed && confirmed == 0; }

  virtual void update()
  {
    changed = false;
    if (!MCP_Is_Valid(pin))
    {
      // Break the sequence and pause gesture timing.
      matchingSamples = 0;
      return;
    }

    const int8_t sample = MCP_Get_Latest(pin);
    if (sample != candidate)
    {
      candidate = sample;
      matchingSamples = 0;
    }

    if (Is_Stable())
      return;

    if (++matchingSamples == MCP_Debounce_Samples)
    {
      // The first confirmed level establishes a baseline without an edge.
      changed = confirmed != Unknown && confirmed != sample;
      confirmed = sample;
    }
  }

  String name;
  uint8_t pin;

private:
  static constexpr int8_t Unknown = -1;
  int8_t confirmed = Unknown;
  int8_t candidate = Unknown;
  uint8_t matchingSamples = 0;
  bool changed = false;
};

struct ButtonType : public InputType
{
  using InputType::InputType;

  // A button held at startup has no matching press. Ignore it until released.
  bool Is_Pressed()    const { return Is_Low() && pressTicks > 0; }
  bool Is_Released()   const { return Is_High(); }
  bool Gets_Pressed()  const { return Gets_Low(); }
  bool Gets_Released() const { return Gets_High() && pressTicks > 0; }

  void update() override
  {
    InputType::update();
    if (!MCP_Is_Valid(pin))
    {
      // Never join two clicks across a communication outage.
      previousShortClick = false;
      return;
    }

    if (Gets_Pressed())
    {
      previousShortClick = previousShortClick && releaseTicks * MCP_Poll_Interval_ms < DoubleClick_ms;
      pressTicks = MCP_Debounce_Samples;
    }
    else if (Gets_High())
    {
      releaseTicks = MCP_Debounce_Samples;
      const bool shortClick = pressTicks > 0 && pressTicks * MCP_Poll_Interval_ms < DoubleClick_ms;
      doubleClick = previousShortClick && shortClick;
      previousShortClick = shortClick;
    }
    else if (Is_Pressed() && pressTicks < UINT8_MAX)
      ++pressTicks;
    else if (Is_Released() && releaseTicks < UINT8_MAX)
      ++releaseTicks;
  }

  uint8_t Press_Duration() const { return Is_Pressed() ? pressTicks : 0; }
  bool Was_Short_Click(uint8_t threshold) const { return Gets_Released() && pressTicks < threshold; }
  bool Was_Double_Click() const { return Gets_Released() && doubleClick; }
  bool Was_Long_Click(uint16_t min_duration_millis = 2500) const
  {
    return Gets_Released() && pressTicks * MCP_Poll_Interval_ms > min_duration_millis;
  }

protected:
  // Count stable polls, including the samples that confirmed each transition.
  uint8_t pressTicks = 0;
  uint8_t releaseTicks = 0;

private:
  static constexpr uint16_t DoubleClick_ms = 600;
  bool previousShortClick = false;
  bool doubleClick = false;
};

struct MorseButtonType : public ButtonType
{
  using ButtonType::ButtonType;

  virtual void update() override
  {
    ButtonType::update();
    if (!MCP_Is_Valid(pin))
    {
      // Discard the partial code and any press spanning the outage.
      pressTicks = 0;
      press_durations.clear();
      return;
    }

    if(Gets_Released())
    {
      press_durations.push_back(pressTicks);
      if(press_durations.size() > max_length)
        press_durations.pop_front();
    }
    else if(Is_Released() && releaseTicks * MCP_Poll_Interval_ms > max_idle_ms)
    {
      // clear it if released for too long
      print();
      press_durations.clear();
    }
  }

  void print()
  {
    if(press_durations.size() > 0)
    {
      String text;

      for(auto x : press_durations)
      {
        if(x * MCP_Poll_Interval_ms > max_dot_ms)
          text += "-";
        else
          text += ".";
        text += int(x);
      }

      log("Morse: " + text);
    }
  }

  bool check(const std::vector<uint8_t> pattern)
  {
    // check if we have expected input size
    if(press_durations.size() != pattern.size())
      return false;

    // start comparing from the end, ignore preceding input
    auto it_duration = press_durations.rbegin();
    auto it_pattern = pattern.rbegin();

    while(it_pattern != pattern.rend())
    {
      if( (*it_pattern > 0) != (*it_duration * MCP_Poll_Interval_ms > max_dot_ms) )
        return false;

      it_duration++;
      it_pattern++;
    }

    return true;
  }

  static constexpr uint16_t max_idle_ms = 3000;
  static constexpr uint16_t max_dot_ms  = 600;
  uint8_t max_length = 10;
  std::list<uint8_t> press_durations;
};

struct DoorType : public InputType
{
  using InputType::InputType;

  bool Is_Open()     const { return Is_High(); }
  bool Is_Closed()   const { return Is_Low(); }
  bool Gets_Open()   const { return Gets_High(); }
  bool Gets_Closed() const { return Gets_Low(); }
};

template <size_t N>
struct DoorGroup
{
  explicit DoorGroup(std::array<const DoorType *, N> members) : doors(members) {}

  bool Is_Open()     const { return anyOpen; }
  bool Is_Closed()   const { return allClosed; }
  bool Gets_Open()   const { return opened; }
  bool Gets_Closed() const { return closed; }

  void update()
  {
    anyOpen = false;
    allClosed = true;
    opened = false;
    for (const auto door : doors)
    {
      anyOpen |= door->Is_Open();
      allClosed &= door->Is_Closed();
      // A second door opening is also an event.
      opened |= door->Gets_Open();
    }

    // Unknown readings must neither close the group nor forget a prior opening.
    closed = wasOpen && allClosed;
    if (anyOpen || allClosed)
      wasOpen = anyOpen;
  }

private:
  std::array<const DoorType *, N> doors;
  bool anyOpen = false;
  bool allClosed = false;
  bool wasOpen = false;
  bool opened = false;
  bool closed = false;
};

template <typename Door, typename Light>
void Update_Door_Light(const Door &door, Light &light, int timeoutSeconds)
{
  if (door.Gets_Open())
    light.Write(1);
  else if (door.Gets_Closed())
    light.Write(0, timeoutSeconds);
}

struct PirSensorSatelLuna;
extern std::vector<PirSensorSatelLuna*> pirSensors;

struct PirSensorSatelLuna
{
  PirSensorSatelLuna(String name, uint8_t detection_pin, uint8_t LED_pin) :
    name      (name),
    detection (name, detection_pin),
    LED       (name + "_LED", LED_pin)
  {
    pirSensors.push_back(this);
  }

  void LED_Off()
  {
    LED.Write(1);
  }

  virtual void update(bool nightlight)
  {
    if(detection.Gets_High())
    {
      if(nightlight)
        LED.Write(0);
    }
    else if(detection.Gets_Low())
    {
      LED.Write(1, PIR_LED_Timeout_Seconds);
    }
  }

  String name;
  InputType detection;
  OutputType LED;
};

struct RollerShutter;
extern std::vector<RollerShutter*> shutters;

struct RollerShutter
{
  RollerShutter(String name, ShutterPins pins) :
    name       (name),
    motor_up   (name + "_Motor_Up",    pins.motorUp),
    motor_down (name + "_Motor_Down",  pins.motorDown),
    button_up  (name + "_Button_Up",   pins.buttonUp),
    button_down(name + "_Button_Down", pins.buttonDown)
  {
    shutters.push_back(this);
  }

  bool Move_Up(int seconds = 60)   { return Move(motor_up, motor_down, seconds); }
  bool Move_Down(int seconds = 60) { return Move(motor_down, motor_up, seconds); }

  void Stop()
  {
    motor_down.Write(0);
    motor_up.Write(0);
  }

  void Update_Buttons()
  {
    // Preserve up-button priority when both buttons change in the same poll.
    const bool up = button_up.Gets_Pressed() || button_up.Gets_Released();
    const auto &button = up ? button_up : button_down;
    if (button.Gets_Pressed() || button.Was_Long_Click() || button.Was_Double_Click())
    {
      if (up)
        Move_Up();
      else
        Move_Down();
    }
    else if (button.Gets_Released())
      Stop();
  }

  void Event(const String &args)
  {
    if(args == "config")
    {
      if (!motor_down.Write(1))
        return;
      motor_down.Write(0, 6);
      if (!motor_up.Write(1))
      {
        Stop();
        return;
      }
      motor_up.Write(0, 6);
    }
    else if(args == "stop")
    {
      Stop();
    }
    else if (args == "up")
      Move_Up();
    else if (args == "down")
      Move_Down();
    else
    {
      const bool up = args.startsWith("up,");
      if (!up && !args.startsWith("down,"))
        return;

      // Accept only whole seconds, bounded by the normal full travel time.
      int seconds = 0;
      for (unsigned i = up ? 3 : 5; i < args.length(); ++i)
      {
        if (args[i] < '0' || args[i] > '9')
          return;
        seconds = seconds * 10 + (args[i] - '0');
        if (seconds > 60)
          return;
      }
      if (seconds == 0)
        return;

      if (up)
        Move_Up(seconds);
      else
        Move_Down(seconds);
    }
  }

private:
  static bool Move(OutputType &active, OutputType &opposite, int seconds)
  {
    // Both directions together are reserved for configuration mode.
    if (seconds <= 0 || seconds > 60 || !opposite.Write(0))
      return false;
    if (!active.Write(1))
      return false;

    return active.Write(0, seconds);
  }

  String name;
  OutputType motor_up;
  OutputType motor_down;
  ButtonType button_up;
  ButtonType button_down;
};
