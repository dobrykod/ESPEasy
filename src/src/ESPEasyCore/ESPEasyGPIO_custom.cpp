#include "../ESPEasyCore/ESPEasyGPIO.h"

/****************************************************************************/
// Central functions for GPIO handling
// **************************************************************************/
#include "../../_Plugin_Helper.h"
#include "../Helpers/I2C_access.h"
#include "../Helpers/ESPEasy_time_calc.h"
#include <array>

void log(String text)
{
  if (loglevelActiveFor(LOG_LEVEL_INFO))
    addLogMove(LOG_LEVEL_INFO, text);
}

void log(String pinName, int8_t state)
{
  log(pinName + '=' + state);
}

typedef std::map<uint8_t, String> PinNamesMap;
PinNamesMap pinNames;

#ifdef USES_P009

constexpr uint8_t MCP_Pin_Disabled = 0;

bool MCP_Pin_Enabled(uint16_t port)
{
  return port != MCP_Pin_Disabled && port <= 128;
}

// The status of all pins of all MCP chips is checked periodically
// We store the latest reading and the previous one
_Alignas(uint64_t) uint16_t MCP_Pin_States[2][8];
// This points to place where the latest reading is stored
int MCP_Pin_States_Latest_Index = 0;
int MCP_Pin_States_Previous_Index() { return (MCP_Pin_States_Latest_Index + 1) % 2; }

int8_t MCP_Get(uint16_t port, int arrayIndex)
{
  if (!MCP_Pin_Enabled(port))
    return -1;
  int unit = (port - 1) / 16;
  int pin  = (port - 1) % 16;
  return (MCP_Pin_States[arrayIndex % 2][unit % 8] >> pin) & 1;
}

int8_t MCP_Get_Latest(uint16_t port)
{
  return MCP_Get(port, MCP_Pin_States_Latest_Index);
}

// Checks for changes on all MCP pins and generates events for them
void MCP_Send_All_Events()
{
  const int latest_index = MCP_Pin_States_Latest_Index;
  const int previous_index = MCP_Pin_States_Previous_Index();

  // Iterate all chips
  for (int unit = 0; unit < 8; ++unit)
  {
    // Most of the time inputs do not change
    // Take closer look only if status of any pin changes
    uint16_t latest = MCP_Pin_States[latest_index][unit];
    uint16_t previous = MCP_Pin_States[previous_index][unit];
    uint16_t diff = latest ^ previous;
    if(diff)
    {
      for (int pin = 0; pin < 16; ++pin)
      {
        if((diff >> pin) & 1)
        {
          uint16_t port = unit * 16 + pin + 1;
          auto it_name = pinNames.find(port);
          if(it_name != pinNames.end())
            log(it_name->second, (latest >> pin) & 1);
        }
      }
    }
  }
}

// One bit per independently read 8-pin bank, for the current poll only.
uint16_t MCP_Valid_Banks = 0;

bool MCP_Is_Valid(uint8_t port)
{
  if (!MCP_Pin_Enabled(port))
    return false;

  const int bank = (port - 1) / 8;
  return (MCP_Valid_Banks & (1u << bank)) != 0;
}

void MCP_Read_All_Pins()
{
  static bool initialized[16] = {};
  static uint32_t failures[16] = {};
  uint16_t validBanks = 0;
  const int nextIndex = MCP_Pin_States_Previous_Index();
  auto previous = reinterpret_cast<uint8_t *>(MCP_Pin_States[MCP_Pin_States_Latest_Index]);
  auto next = reinterpret_cast<uint8_t *>(MCP_Pin_States[nextIndex]);

  // Keep the last sample for each bank whose read fails.
  memcpy(next, previous, sizeof(MCP_Pin_States[0]));
  for (int bank = 0; bank < 16; ++bank)
  {
    const uint8_t address = 0x20 + bank / 2;
    const uint8_t reg = (bank % 2 == 0) ? MCP23017_GPIOA : MCP23017_GPIOB;
    uint8_t value;
    if (!GPIO_MCP_ReadRegister(address, reg, &value))
    {
      // Log once per outage, even if an expander is permanently offline.
      if (++failures[bank] == 1)
        addLogMove(LOG_LEVEL_ERROR, strformat(F("MCP23017: I2C read failed at 0x%02X reg 0x%02X"), address, reg));
      continue;
    }

    if (failures[bank] > 0)
    {
      addLogMove(LOG_LEVEL_INFO, strformat(F("MCP23017: I2C recovered at 0x%02X reg 0x%02X after %lu failed reads"),
                                           address, reg, static_cast<unsigned long>(failures[bank])));
      failures[bank] = 0;
    }

    // The first successful sample establishes a baseline, even after startup errors.
    if (!initialized[bank])
    {
      previous[bank] = value;
      initialized[bank] = true;
    }
    next[bank] = value;
    validBanks |= 1u << bank;
  }
  MCP_Pin_States_Latest_Index = nextIndex;
  MCP_Valid_Banks = validBanks;
}

constexpr int Front_LED_Timeout_Seconds     = 30;
constexpr int Garaz_LED_1_Timeout_Seconds   = 300;
constexpr int Kotlownia_LED_Timeout_Seconds = 120;
constexpr int PIR_LED_Timeout_Seconds       = 30;
constexpr int Wiata_LED_Timeout_Seconds     = 300;
constexpr int Wiatrolap_LED_Timeout_Seconds = 300;

constexpr int Dzwonek_Pulse_ms              = 150;
constexpr int Furtka_Zamek_Pulse_ms         = 20;
constexpr int Furtka_LED_Pulse_ms           = 200;
constexpr int Garaz_Brama_Pulse_ms          = 200;

// Consecutive matching polls required for each input (1 disables filtering).
constexpr uint8_t MCP_Debounce_Samples = 3;
static_assert(MCP_Debounce_Samples > 0, "Debounce requires at least one sample");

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

  void Toogle()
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

  void Toogle()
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
std::list<InputType*> inputs;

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
      previousShortClick = previousShortClick && releaseTicks < DoubleClickTicks;
      pressTicks = MCP_Debounce_Samples;
    }
    else if (Gets_High())
    {
      releaseTicks = MCP_Debounce_Samples;
      const bool shortClick = pressTicks > 0 && pressTicks < DoubleClickTicks;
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
    return Gets_Released() && pressTicks > min_duration_millis / 100;
  }

protected:
  // Count stable polls, including the samples that confirmed each transition.
  uint8_t pressTicks = 0;
  uint8_t releaseTicks = 0;

private:
  static constexpr uint8_t DoubleClickTicks = 6;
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
    else if(Is_Released() && releaseTicks > max_idle_time)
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
        if(x > max_dot_time)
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
      if( (*it_pattern > 0) != (*it_duration > max_dot_time) )
        return false;

      it_duration++;
      it_pattern++;
    }

    return true;
  }

  const uint8_t max_idle_time = 30; // in deciseconds
  const uint8_t max_dot_time  =  6; // in deciseconds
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
std::list<PirSensorSatelLuna*> pirSensors;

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
std::list<RollerShutter*> shutters;

struct RollerShutter
{ 
  RollerShutter(String name, uint8_t motor_up_pin, uint8_t motor_down_pin, uint8_t button_up_pin, uint8_t button_down_pin) :
    name       (name),
    motor_up   (name + "_Motor_Up",    motor_up_pin),
    motor_down (name + "_Motor_Down",  motor_down_pin),
    button_up  (name + "_Button_Up",   button_up_pin),
    button_down(name + "_Button_Down", button_down_pin)
  {
    shutters.push_back(this);
  }

  bool Move_Up(int duration = 60)
  {
    // Assure only one motor is on at a time to avoid entering shutters config mode
    if( !motor_down.Write(0) )
      return false;

    if( !motor_up.Write(1) )
      return false;

    // Schedule disabling motor
    if(duration > 0)
      return motor_up.Write(0, duration);
    else
      return true;
  }

  bool Move_Down(int duration = 60)
  {
    // Assure only one motor is on at a time to avoid entering shutters config mode
    if( !motor_up.Write(0) )
      return false;

    if( !motor_down.Write(1) )
      return false;

    // Schedule disabling motor
    if(duration > 0)
      return motor_down.Write(0, duration);
    else
      return true;
  }

  void Stop()
  {
    motor_down.Write(0);
    motor_up.Write(0);
  }

  void Event(String args)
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

  String name;
  OutputType motor_up;
  OutputType motor_down;
  ButtonType button_up;
  ButtonType button_down;
};

// MCP GPIO port assignements
// Pins 33-48 are damaged.
// Pins 49-64 are damaged.
// Pins 81-96 are damaged.

const uint16_t Front_LED_Pin = MCP_Pin_Disabled;
const uint16_t Wiata_Przycisk_Pin = MCP_Pin_Disabled;

const uint16_t Poddasze_LED_Pin = 1;
const uint16_t Kotlownia_LED_Pin = 2;
const uint16_t Garaz_LED_1_Pin = 5;
const uint16_t Schody_LED_Pin = 4;
const uint16_t Garaz_LED_2_Pin = 3;
const uint16_t Korytarz_LED_Pin = 6;
const uint16_t Wiatrolap_LED_Pin = 7;
const uint16_t Podjazd_LED_Pin = 9;
const uint16_t Garaz_Wentylator_Pin = 10;
const uint16_t Wiata_LED_Pin = 11;
const uint16_t Dzwonek_Pin = 12;
const uint16_t Front_Drzwi_Pin = 29;
const uint16_t Garaz_Brama_Pin = 31;
const uint16_t Garaz_Brama_Sec_Pin = 32;
const uint16_t Garaz_Przycisk_Lewy_Pin = 65;
const uint16_t Poddasze_Przycisk_1_Pin = 66;
const uint16_t Garaz_Drzwi_Pin = 67;
const uint16_t Kotlownia_Przycisk_Pin = 68;
const uint16_t Wiatrolap_Drzwi_Pin = 69;
const uint16_t Kotlownia_Drzwi_Pin = 70;
const uint16_t Wiatrolap_Przycisk_1_Pin = 72; // Lewy górny
const uint16_t Wiatrolap_Przycisk_5_Pin = 73; // Dolny
const uint16_t Schody_Przycisk_Prawy_Parter_Pin = 75;
const uint16_t Schody_Przycisk_Lewy_Poddasze_Pin = 76;
const uint16_t Schody_Przycisk_Lewy_Parter_Pin = 77;
const uint16_t Schody_Przycisk_Prawy_Poddasze_Pin = 78;
const uint16_t Kominek_Przycisk_Lewy_Pin = 79;
const uint16_t Kominek_Przycisk_Prawy_Pin = 80;
const uint16_t Poddasze_Przycisk_2_Pin = 97;
const uint16_t Garaz_Przycisk_Prawy_Pin = 98;
const uint16_t Furtka_Przycisk_Pin = 99;
const uint16_t Wiatrolap_PIR_LED_Pin = 100;
const uint16_t Wiatrolap_PIR_Pin = 101;
const uint16_t Poddasze_PIR_Pin = 102;
const uint16_t Wiatrolap_Przycisk_4_Pin = 103; // Prawy środkowy
const uint16_t Wiatrolap_Przycisk_2_Pin = 104; // Prawy górny
const uint16_t Wiatrolap_Przycisk_3_Pin = 105; // Lewy środkowy
const uint16_t Poddasze_PIR_LED_Pin = 106;
const uint16_t Wiata_Drzwi_Pin = 108;
const uint16_t Spare_1_Pin = 117;
const uint16_t Spare_2_Pin = 118;
const uint16_t Furtka_Zamek_Pin = 119;
const uint16_t Furtka_LED_Pin = 120;

const std::vector<uint8_t> Furtka_Code = {0,0,1,1,0,1};

#define CONCAT_(a, b) a##b
#define CONCAT(a, b) CONCAT_(a, b)
#define CREATE_OUTPUT(name) OutputType name(#name, CONCAT(name, _Pin))
#define CREATE_BUTTON(name) ButtonType name(#name, CONCAT(name, _Pin))
#define CREATE_MORSE(name) MorseButtonType name(#name, CONCAT(name, _Pin))
#define CREATE_DOOR(name) DoorType name(#name, CONCAT(name, _Pin))
#define CREATE_SHUTTER(name, motor_up, motor_down, button_up, button_down) RollerShutter name(#name, motor_up, motor_down, button_up, button_down)
#define CREATE_PIR(name) PirSensorSatelLuna name(#name, CONCAT(name, _Pin), CONCAT(name, _LED_Pin))

CREATE_OUTPUT(Spare_1);
CREATE_OUTPUT(Spare_2);
CREATE_OUTPUT(Furtka_LED);
CREATE_OUTPUT(Furtka_Zamek);
CREATE_OUTPUT(Dzwonek);
CREATE_OUTPUT(Podjazd_LED);
CREATE_OUTPUT(Front_LED);
BlinkingLight Wiatrolap_LED("Wiatrolap_LED", Wiatrolap_LED_Pin);
CREATE_OUTPUT(Kotlownia_LED);
CREATE_OUTPUT(Garaz_Wentylator);
CREATE_OUTPUT(Garaz_Brama);
CREATE_OUTPUT(Garaz_Brama_Sec);
CREATE_OUTPUT(Garaz_LED_1);
CREATE_OUTPUT(Garaz_LED_2);
CREATE_OUTPUT(Wiata_LED);
CREATE_OUTPUT(Korytarz_LED);
CREATE_OUTPUT(Schody_LED);
CREATE_OUTPUT(Poddasze_LED);

CREATE_MORSE (Furtka_Przycisk);
CREATE_BUTTON(Wiatrolap_Przycisk_1);
CREATE_BUTTON(Wiatrolap_Przycisk_2);
CREATE_BUTTON(Wiatrolap_Przycisk_3);
CREATE_BUTTON(Wiatrolap_Przycisk_4);
CREATE_BUTTON(Wiatrolap_Przycisk_5);
CREATE_BUTTON(Kotlownia_Przycisk);
CREATE_BUTTON(Garaz_Przycisk_Lewy);
CREATE_BUTTON(Garaz_Przycisk_Prawy);
CREATE_BUTTON(Wiata_Przycisk);
CREATE_BUTTON(Kominek_Przycisk_Lewy);
CREATE_BUTTON(Kominek_Przycisk_Prawy);
CREATE_BUTTON(Schody_Przycisk_Lewy_Parter);
CREATE_BUTTON(Schody_Przycisk_Prawy_Parter);
CREATE_BUTTON(Schody_Przycisk_Lewy_Poddasze);
CREATE_BUTTON(Schody_Przycisk_Prawy_Poddasze);
CREATE_BUTTON(Poddasze_Przycisk_1);
CREATE_BUTTON(Poddasze_Przycisk_2);

CREATE_DOOR(Front_Drzwi);
CREATE_DOOR(Wiatrolap_Drzwi);
CREATE_DOOR(Kotlownia_Drzwi);
CREATE_DOOR(Garaz_Drzwi);
CREATE_DOOR(Wiata_Drzwi);

DoorGroup<3> Wiatrolap_Doors({&Wiatrolap_Drzwi, &Front_Drzwi, &Kotlownia_Drzwi});
DoorGroup<2> Kotlownia_Doors({&Kotlownia_Drzwi, &Garaz_Drzwi});
DoorGroup<2> Garaz_Doors({&Wiata_Drzwi, &Garaz_Drzwi});

CREATE_SHUTTER(Kuchnia_Roleta_N, 109, 110, 17, 18);
CREATE_SHUTTER(Kuchnia_Roleta_E, 126, 125, 19, 20);
CREATE_SHUTTER(Poddasze_Roleta_S,124, 123, 28, 27);
CREATE_SHUTTER(Poddasze_Roleta_N,121, 122, 26, 25);
CREATE_SHUTTER(Salon_Roleta,     114, 113, 23, 24);
CREATE_SHUTTER(Jadalnia_Roleta,  112, 111, 21, 22);

CREATE_PIR(Wiatrolap_PIR);
CREATE_PIR(Poddasze_PIR);

bool doorbell_switch_enabled    = true;
bool garage_door_switch_enabled = false;
bool light_switches_enabled     = true;
bool shutter_switches_enabled   = false;

void Switch_Event(bool & enabled, const String & args)
{
  if(args == "enable")
    enabled = true;
  else if(args == "disable")
    enabled = false;
}

void ring(String args = "")
{
  Dzwonek.Pulse_Milliseconds(Dzwonek_Pulse_ms);
}

void furtka(String args = "")
{
  Furtka_Zamek.Pulse_Milliseconds(Furtka_Zamek_Pulse_ms);
  Wiatrolap_LED.Blink();
}

void brama_gar(String args = "")
{
  // Emulate clicking button
  Garaz_Brama.Pulse_Milliseconds(Garaz_Brama_Pulse_ms);
}

void osw_wylacz(String args = "")
{
  Front_LED.Write        (0);
  Wiata_LED.Write        (0);
  Garaz_LED_1.Write      (0);
  Garaz_LED_2.Write      (0);
  Wiatrolap_LED.Write    (0);
  Kotlownia_LED.Write    (0);
  Korytarz_LED.Write     (0);
  Schody_LED.Write       (0);
  Poddasze_LED.Write     (0);
  Garaz_Wentylator.Write (0);
}

void parter_up(String args = "")
{
  Salon_Roleta.Move_Up();
  Jadalnia_Roleta.Move_Up();
  Kuchnia_Roleta_N.Move_Up();
  Kuchnia_Roleta_E.Move_Up();
}

void parter_down(String args = "")
{
  Salon_Roleta.Move_Down();
  Jadalnia_Roleta.Move_Down();
  Kuchnia_Roleta_N.Move_Down();
  Kuchnia_Roleta_E.Move_Down();
}

std::map<String, std::function<void(String)>> event_callbacks =
{
  // can be used as HTML command ip_address/control?cmd=event,xxx
  {"osw_podjazd",    [&](String args) { Podjazd_LED.Toogle();          }},

  {"wentylator_gar", [&](String args) { Garaz_Wentylator.Toogle();     }},
  {"osw_wiata",      [&](String args) { Wiata_LED.Toogle();            }},
  {"osw_gar",        [&](String args) { Garaz_LED_1.Toogle();          }},
  {"osw_gar_2",      [&](String args) { Garaz_LED_2.Toogle();          }},
  {"osw_wiatrolap",  [&](String args) { Wiatrolap_LED.Toogle();        }},
  {"osw_kot",        [&](String args) { Kotlownia_LED.Toogle();        }},
  {"osw_korytarz",   [&](String args) { Korytarz_LED.Toogle();         }},
  {"osw_schody",     [&](String args) { Schody_LED.Toogle();           }},
  {"osw_pietro",     [&](String args) { Poddasze_LED.Toogle();         }},
  {"osw_wylacz",     osw_wylacz                                         },

  {"salon",          [&](String args) { Salon_Roleta.Event(args);      }},
  {"jadalnia",       [&](String args) { Jadalnia_Roleta.Event(args);   }},
  {"kuchnia_n",      [&](String args) { Kuchnia_Roleta_N.Event(args);  }},
  {"kuchnia_e",      [&](String args) { Kuchnia_Roleta_E.Event(args);  }},
  {"poddasze_n",     [&](String args) { Poddasze_Roleta_N.Event(args); }},
  {"poddasze_s",     [&](String args) { Poddasze_Roleta_S.Event(args); }},
  {"parter_up",      parter_up                                          },
  {"parter_down",    parter_down                                        },

  {"brama_gar",      brama_gar                                          },
  {"furtka",         furtka                                             },
  {"ring",           ring                                               },

  {"doorbell_switch",    [](String args) { Switch_Event(doorbell_switch_enabled,    args); }},
  {"garage_door_switch", [](String args) { Switch_Event(garage_door_switch_enabled, args); }},
  {"light_switches",     [](String args) { Switch_Event(light_switches_enabled,     args); }},
  {"shutter_switches",   [](String args) { Switch_Event(shutter_switches_enabled,   args); }}
};

// It is used to decide about using lights.
void Calc_Nightlight(bool & nightlight, bool & changed)
{
  // minutes since midnight
  int m_sunrise = node_time.sunRise.tm_hour  * 60 + node_time.sunRise.tm_min;
  int m_sunset  = node_time.sunSet.tm_hour   * 60 + node_time.sunSet.tm_min;
  int m_now     = node_time.local_tm.tm_hour * 60 + node_time.local_tm.tm_min;

  // Offset in minutes is used to turn lights on sooner and turn them off later
  int m_offset = 60;

  bool new_value = (m_now < m_sunrise + m_offset) || (m_sunset - m_offset < m_now);

  changed = (nightlight != new_value);
  nightlight = new_value;
}
static void Initialize_Outputs()
{
  // Extra call to MCP_Read_All_Pins to initialize states at MCP_Pin_States_Previous_Index
  MCP_Read_All_Pins();

  Spare_1.Write          (0);
  Spare_2.Write          (0);
  Podjazd_LED.Write      (1);
  Garaz_Brama_Sec.Write  (1);
  Garaz_Wentylator.Write (0);
  Front_LED.Write        (0);
  Furtka_Zamek.Write     (0);
  Dzwonek.Write          (0);

  for(auto shutter : shutters)
    shutter->Stop();

  for (auto sensor : pirSensors)
    sensor->LED_Off();
}

static void Update_Inputs()
{
  Wiatrolap_LED.update();
  MCP_Read_All_Pins();

  for (auto input : inputs)
    input->update();
}

static void Update_Door_Groups()
{
  Wiatrolap_Doors.update();
  Kotlownia_Doors.update();
  Garaz_Doors.update();
}

static void Update_PIR_Sensors(bool nightlight)
{
  for (auto sensor : pirSensors)
    sensor->update(nightlight);
}

static void Handle_Nightlight_Change(bool nightlight)
{
  if(nightlight == false)
    osw_wylacz();

  for (auto sensor : pirSensors)
    sensor->LED_Off();
}

static void Handle_Door_Lights(bool nightlight)
{
  if(nightlight)
  {
    Update_Door_Light(Wiatrolap_Doors, Wiatrolap_LED, Wiatrolap_LED_Timeout_Seconds);
    Update_Door_Light(Kotlownia_Doors, Kotlownia_LED, Kotlownia_LED_Timeout_Seconds);
    Update_Door_Light(Wiata_Drzwi, Wiata_LED, Wiata_LED_Timeout_Seconds);
    Update_Door_Light(Front_Drzwi, Front_LED, Front_LED_Timeout_Seconds);
  }

  Update_Door_Light(Garaz_Doors, Garaz_LED_1, Garaz_LED_1_Timeout_Seconds);
}

static void Handle_Garage_Door_Switch()
{
  if(Garaz_Przycisk_Prawy.Gets_Pressed())
    brama_gar();
}

static void Handle_Light_Switches()
{
  if(Kominek_Przycisk_Lewy.Gets_Pressed())
    Korytarz_LED.Toogle();

  if(Kominek_Przycisk_Prawy.Gets_Pressed())
    Wiatrolap_LED.Toogle();

  if(Wiatrolap_Przycisk_5.Gets_Pressed())
    Wiatrolap_LED.Toogle();

  if(// Press two buttons at the same time
    (Wiatrolap_Przycisk_1.Gets_Pressed() && Wiatrolap_Przycisk_3.Is_Pressed()) ||
    (Wiatrolap_Przycisk_3.Gets_Pressed() && Wiatrolap_Przycisk_1.Is_Pressed())
    )
  {
    furtka();
  }

  if(Kotlownia_Przycisk.Gets_Pressed())
    Kotlownia_LED.Toogle();

  // A long press can only be recognized once the button is stable.
  constexpr uint8_t Garage_Long_Press_Samples = MCP_Debounce_Samples > 10 ? MCP_Debounce_Samples : 10;
  if(Garaz_Przycisk_Lewy.Press_Duration() == Garage_Long_Press_Samples)
    Garaz_LED_2.Toogle();
  else if(Garaz_Przycisk_Lewy.Was_Short_Click(Garage_Long_Press_Samples))
    Garaz_LED_1.Toogle();

  if(Wiata_Przycisk.Gets_Pressed())
    Wiata_LED.Toogle();

  if(Schody_Przycisk_Lewy_Parter.Gets_Pressed())
    Schody_LED.Toogle();

  if(Schody_Przycisk_Prawy_Parter.Gets_Pressed())
    Korytarz_LED.Toogle();

  if(Schody_Przycisk_Lewy_Poddasze.Gets_Pressed())
    Schody_LED.Toogle();

  if(Schody_Przycisk_Prawy_Poddasze.Gets_Pressed())
    Poddasze_LED.Toogle();

  if(Poddasze_Przycisk_1.Gets_Pressed() || Poddasze_Przycisk_2.Gets_Pressed())
    Poddasze_LED.Toogle();
}

static void Handle_Doorbell_Switch()
{
  if(Furtka_Przycisk.Gets_Pressed())
  {
    Furtka_LED.Pulse_Milliseconds(Furtka_LED_Pulse_ms);
    if(Furtka_Przycisk.press_durations.size() == 0)
      ring();
  }
  else if(Furtka_Przycisk.Gets_Released())
  {
    if(Furtka_Przycisk.check(Furtka_Code))
      furtka();
  }
}

static void Handle_Shutter_Switches()
{
  for(auto shutter : shutters)
  {
    if(shutter->button_up.Gets_Released())
    {
      if(shutter->button_up.Was_Long_Click() || shutter->button_up.Was_Double_Click())
        shutter->Move_Up(60);
      else
        shutter->Stop();
    }
    else if(shutter->button_up.Gets_Pressed())
    {
      shutter->Move_Up();
    }
    else if(shutter->button_down.Gets_Released())
    {
      if(shutter->button_down.Was_Long_Click() || shutter->button_down.Was_Double_Click())
        shutter->Move_Down(60);
      else
        shutter->Stop();
    }
    else if(shutter->button_down.Gets_Pressed())
    {
      shutter->Move_Down();
    }
  }
}

#endif

void GPIO_Monitor10xSec_MyHome()
{
#ifdef USES_P009
  static bool nightlight = true;
  static bool initialized = false;
  bool nightlight_changed;
  Calc_Nightlight(nightlight, nightlight_changed);

  if (!initialized)
  {
    Initialize_Outputs();
    initialized = true;
    nightlight_changed = true;
  }

  Update_Inputs();
  Update_Door_Groups();
  Update_PIR_Sensors(nightlight);
  MCP_Send_All_Events();

  if (nightlight_changed)
    Handle_Nightlight_Change(nightlight);

  Handle_Door_Lights(nightlight);

  if (garage_door_switch_enabled)
    Handle_Garage_Door_Switch();
  if (light_switches_enabled)
    Handle_Light_Switches();
  if (doorbell_switch_enabled)
    Handle_Doorbell_Switch();
  if (shutter_switches_enabled)
    Handle_Shutter_Switches();
#endif
}

void Event_Hook(const String& event)
{
#ifdef USES_P009
  int index = event.indexOf('=');

  String cmd;
  String arg;

  if(index > 0)
  {
    cmd = event.substring(0, index);
    arg = event.substring(index + 1);
  }
  else
  {
    cmd = event;
  }

  auto it = event_callbacks.find(cmd);
  if(it != event_callbacks.end())
    it->second(arg);
#endif
}
