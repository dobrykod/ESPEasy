#include "../../_Plugin_Helper.h"
#include "ESPEasyGPIO_custom.h"

#ifdef USES_P009
#include "ESPEasyGPIO_devices.h"

// Register devices only after these containers have been constructed.
PinNamesMap pinNames;
std::vector<InputType*> inputs;
std::vector<PirSensorSatelLuna*> pirSensors;
std::vector<RollerShutter*> shutters;

void log(String text)
{
  if (loglevelActiveFor(LOG_LEVEL_INFO))
    addLogMove(LOG_LEVEL_INFO, text);
}

void log(String pinName, int8_t state)
{
  log(pinName + '=' + state);
}

bool MCP_Pin_Enabled(uint16_t port)
{
  return port != MCP_Pin_Disabled && port <= 128;
}

struct MCP_Snapshot
{
  std::array<uint8_t, 16> banks{};
  uint16_t validBanks = 0;
};

static MCP_Snapshot currentPins, previousPins;

int8_t MCP_Get_Latest(uint16_t port)
{
  if (!MCP_Pin_Enabled(port))
    return -1;

  return (currentPins.banks[(port - 1) / 8] >> ((port - 1) % 8)) & 1;
}

bool MCP_Is_Valid(uint8_t port)
{
  if (!MCP_Pin_Enabled(port))
    return false;

  const int bank = (port - 1) / 8;
  return (currentPins.validBanks & (1u << bank)) != 0;
}

void MCP_Log_Pin_Changes()
{
  for (size_t bank = 0; bank < currentPins.banks.size(); ++bank)
  {
    const uint8_t diff = currentPins.banks[bank] ^ previousPins.banks[bank];
    if (!diff)
      continue;

    for (int bit = 0; bit < 8; ++bit)
    {
      if (!(diff & (1u << bit)))
        continue;

      const uint8_t port = bank * 8 + bit + 1;
      const auto name = pinNames.find(port);
      if (name != pinNames.end())
        log(name->second, MCP_Get_Latest(port));
    }
  }
}

void MCP_Read_All_Pins()
{
  static bool initialized[16] = {};
  static uint32_t failures[16] = {};
  // Failed reads leave the previous level intact but clear its validity.
  previousPins = currentPins;
  currentPins.validBanks = 0;
  for (size_t bank = 0; bank < currentPins.banks.size(); ++bank)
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
      previousPins.banks[bank] = value;
      initialized[bank] = true;
    }
    currentPins.banks[bank] = value;
    currentPins.validBanks |= 1u << bank;
  }
}

const std::vector<uint8_t> Furtka_Code = {0,0,1,1,0,1};

#define CONCAT_(a, b) a##b
#define CONCAT(a, b) CONCAT_(a, b)
#define CREATE_OUTPUT(name) OutputType name(#name, CONCAT(name, _Pin))
#define CREATE_BUTTON(name) ButtonType name(#name, CONCAT(name, _Pin))
#define CREATE_MORSE(name) MorseButtonType name(#name, CONCAT(name, _Pin))
#define CREATE_DOOR(name) DoorType name(#name, CONCAT(name, _Pin))
#define CREATE_SHUTTER(name) RollerShutter name(#name, CONCAT(name, _Pins))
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

CREATE_SHUTTER(Kuchnia_Roleta_N);
CREATE_SHUTTER(Kuchnia_Roleta_E);
CREATE_SHUTTER(Poddasze_Roleta_S);
CREATE_SHUTTER(Poddasze_Roleta_N);
CREATE_SHUTTER(Salon_Roleta);
CREATE_SHUTTER(Jadalnia_Roleta);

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

void ring(const String & = "")
{
  Dzwonek.Pulse_Milliseconds(Dzwonek_Pulse_ms);
}

void furtka(const String & = "")
{
  Furtka_Zamek.Pulse_Milliseconds(Furtka_Zamek_Pulse_ms);
  Wiatrolap_LED.Blink();
}

void brama_gar(const String & = "")
{
  // Emulate clicking button
  Garaz_Brama.Pulse_Milliseconds(Garaz_Brama_Pulse_ms);
}

void osw_wylacz(const String & = "")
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

void parter_up(const String & = "")
{
  Salon_Roleta.Move_Up();
  Jadalnia_Roleta.Move_Up();
  Kuchnia_Roleta_N.Move_Up();
  Kuchnia_Roleta_E.Move_Up();
}

void parter_down(const String & = "")
{
  Salon_Roleta.Move_Down();
  Jadalnia_Roleta.Move_Down();
  Kuchnia_Roleta_N.Move_Down();
  Kuchnia_Roleta_E.Move_Down();
}

using EventCallback = void (*)(const String &);
static const std::map<String, EventCallback> event_callbacks =
{
  // HTTP example: /control?cmd=event,salon=up,10
  {"osw_podjazd",         [](const String &) { Podjazd_LED.Toggle(); }},

  {"wentylator_gar",      [](const String &) { Garaz_Wentylator.Toggle(); }},
  {"osw_wiata",           [](const String &) { Wiata_LED.Toggle(); }},
  {"osw_gar",             [](const String &) { Garaz_LED_1.Toggle(); }},
  {"osw_gar_2",           [](const String &) { Garaz_LED_2.Toggle(); }},
  {"osw_wiatrolap",       [](const String &) { Wiatrolap_LED.Toggle(); }},
  {"osw_kot",             [](const String &) { Kotlownia_LED.Toggle(); }},
  {"osw_korytarz",        [](const String &) { Korytarz_LED.Toggle(); }},
  {"osw_schody",          [](const String &) { Schody_LED.Toggle(); }},
  {"osw_pietro",          [](const String &) { Poddasze_LED.Toggle(); }},
  {"osw_wylacz",          osw_wylacz},

  {"salon",               [](const String &args) { Salon_Roleta.Event(args); }},
  {"jadalnia",            [](const String &args) { Jadalnia_Roleta.Event(args); }},
  {"kuchnia_n",           [](const String &args) { Kuchnia_Roleta_N.Event(args); }},
  {"kuchnia_e",           [](const String &args) { Kuchnia_Roleta_E.Event(args); }},
  {"poddasze_n",          [](const String &args) { Poddasze_Roleta_N.Event(args); }},
  {"poddasze_s",          [](const String &args) { Poddasze_Roleta_S.Event(args); }},
  {"parter_up",           parter_up},
  {"parter_down",         parter_down},

  {"brama_gar",           brama_gar},
  {"furtka",              furtka},
  {"ring",                ring},

  {"doorbell_switch",     [](const String &args) { Switch_Event(doorbell_switch_enabled,    args); }},
  {"garage_door_switch",  [](const String &args) { Switch_Event(garage_door_switch_enabled, args); }},
  {"light_switches",      [](const String &args) { Switch_Event(light_switches_enabled,     args); }},
  {"shutter_switches",    [](const String &args) { Switch_Event(shutter_switches_enabled,   args); }},
};

// It is used to decide about using lights.
void Update_Nightlight(bool & nightlight, bool & changed)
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
  // Capture the raw levels before initializing outputs.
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
    Korytarz_LED.Toggle();

  if(Kominek_Przycisk_Prawy.Gets_Pressed())
    Wiatrolap_LED.Toggle();

  if(Wiatrolap_Przycisk_5.Gets_Pressed())
    Wiatrolap_LED.Toggle();

  if(// Press two buttons at the same time
    (Wiatrolap_Przycisk_1.Gets_Pressed() && Wiatrolap_Przycisk_3.Is_Pressed()) ||
    (Wiatrolap_Przycisk_3.Gets_Pressed() && Wiatrolap_Przycisk_1.Is_Pressed())
    )
  {
    furtka();
  }

  if(Kotlownia_Przycisk.Gets_Pressed())
    Kotlownia_LED.Toggle();

  constexpr unsigned holdSamples = (1000 + MCP_Poll_Interval_ms - 1) / MCP_Poll_Interval_ms;
  constexpr unsigned Garage_Long_Press_Samples = holdSamples < MCP_Debounce_Samples ? MCP_Debounce_Samples : holdSamples;
  if(Garaz_Przycisk_Lewy.Press_Duration() == Garage_Long_Press_Samples)
    Garaz_LED_2.Toggle();
  else if(Garaz_Przycisk_Lewy.Was_Short_Click(Garage_Long_Press_Samples))
    Garaz_LED_1.Toggle();

  if(Wiata_Przycisk.Gets_Pressed())
    Wiata_LED.Toggle();

  if(Schody_Przycisk_Lewy_Parter.Gets_Pressed())
    Schody_LED.Toggle();

  if(Schody_Przycisk_Prawy_Parter.Gets_Pressed())
    Korytarz_LED.Toggle();

  if(Schody_Przycisk_Lewy_Poddasze.Gets_Pressed())
    Schody_LED.Toggle();

  if(Schody_Przycisk_Prawy_Poddasze.Gets_Pressed())
    Poddasze_LED.Toggle();

  if(Poddasze_Przycisk_1.Gets_Pressed() || Poddasze_Przycisk_2.Gets_Pressed())
    Poddasze_LED.Toggle();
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
  for (auto shutter : shutters)
    shutter->Update_Buttons();
}

static void Handle_Home_Event(const String& event)
{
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
}

#endif

void GPIO_Monitor_MyHome_50Hz_Tick()
{
#ifdef USES_P009
  static bool nightlight = true;
  static bool initialized = false;
  bool nightlight_changed;
  Update_Nightlight(nightlight, nightlight_changed);

  if (!initialized)
  {
    Initialize_Outputs();
    initialized = true;
    nightlight_changed = true;
  }

  Update_Inputs();
  Update_Door_Groups();
  Update_PIR_Sensors(nightlight);
  MCP_Log_Pin_Changes();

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
  Handle_Home_Event(event);
#endif
}
