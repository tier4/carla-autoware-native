// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Settings/CarlaSettings.h"
#include "Carla.h"
#include "Carla/Util/IniFile.h"

#include <util/ue-header-guard-begin.h>
#include "Misc/ConfigCacheIni.h"
#include "Misc/CommandLine.h"
#include "Engine/DirectionalLight.h"
#include "Engine/Engine.h"
#include "Engine/PointLight.h"
#include "Engine/PostProcessVolume.h"
#include "Engine/StaticMesh.h"
#include "Kismet/GameplayStatics.h"
#include "Materials/MaterialInstance.h"
#include "UObject/Package.h"
#include "Math/UnrealMathUtility.h"
#include <util/ue-header-guard-end.h>

#if defined(WITH_ROS2)
#include <util/disable-ue4-macros.h>
#include <carla/ros2/StampClock.h>
#include <util/enable-ue4-macros.h>
#endif

#include <string>
#include <vector>


// INI file sections.
#define S_CARLA_SERVER          TEXT("CARLA/Server")
#define S_CARLA_QUALITYSETTINGS TEXT("CARLA/QualitySettings")

// =============================================================================
// -- Static variables & constants ---------------------------------------------
// =============================================================================

const FName UCarlaSettings::CARLA_ROAD_TAG = FName("CARLA_ROAD");
const FName UCarlaSettings::CARLA_SKY_TAG = FName("CARLA_SKY");

// =============================================================================
// -- Static methods -----------------------------------------------------------
// =============================================================================

static EQualityLevel QualityLevelFromString(
    const FString &SQualitySettingsLevel,
    const EQualityLevel Default = EQualityLevel::INVALID)
{
  if (SQualitySettingsLevel.Equals("Low"))
  {
    return EQualityLevel::Low;
  }
  if (SQualitySettingsLevel.Equals("Medium"))
  {
    return EQualityLevel::Medium;
  }
  if (SQualitySettingsLevel.Equals("High"))
  {
    return EQualityLevel::High;
  }
  if (SQualitySettingsLevel.Equals("Epic"))
  {
    return EQualityLevel::Epic;
  }
  return Default;
}

FString QualityLevelToString(EQualityLevel QualitySettingsLevel)
{
  static_assert(TIsEnumClass<EQualityLevel>::Value);
  return StaticEnum<EQualityLevel>()->GetNameStringByValue((int64)QualitySettingsLevel);
}

static void LoadSettingsFromConfig(
    const FIniFile &ConfigFile,
    UCarlaSettings &Settings,
    const bool bLoadCarlaServerSection)
{
  // CarlaServer.
  if (bLoadCarlaServerSection)
  {
    ConfigFile.GetInt(S_CARLA_SERVER,    TEXT("WorldPort"), Settings.RPCPort);
    ConfigFile.GetInt(S_CARLA_SERVER,    TEXT("RPCPort"), Settings.RPCPort);
    Settings.StreamingPort = Settings.RPCPort + 1u;
    Settings.SecondaryPort = Settings.RPCPort + 2u;
    ConfigFile.GetInt(S_CARLA_SERVER,    TEXT("StreamingPort"), Settings.StreamingPort);
    ConfigFile.GetInt(S_CARLA_SERVER,    TEXT("SecondaryPort"), Settings.SecondaryPort);
    FString Tmp;
    ConfigFile.GetString(S_CARLA_SERVER, TEXT("PrimaryIP"), Tmp);
    Settings.PrimaryIP = TCHAR_TO_UTF8(*Tmp);
    ConfigFile.GetInt(S_CARLA_SERVER,    TEXT("PrimaryPort"), Settings.PrimaryPort);
    // tier4: the ROS 2 middleware can also come from the settings file
    // ([CARLA/Server] RmwName=cyclonedds); -rmw= on the command line still wins.
    FString RmwFromFile;
    ConfigFile.GetString(S_CARLA_SERVER, TEXT("RmwName"), RmwFromFile);
    if (!RmwFromFile.IsEmpty())
    {
      Settings.RmwName = RmwFromFile.ToLower();
    }
    // tier4: leaf of the ROS2 camera image topics (see UCarlaSettings).
    ConfigFile.GetString(S_CARLA_SERVER, TEXT("ROS2CameraImageTopic"), Settings.ROS2CameraImageTopic);
    // tier4: optional sensor QoS (see UCarlaSettings).
    ConfigFile.GetString(S_CARLA_SERVER, TEXT("ROS2CameraQos"), Settings.ROS2CameraQos);
    ConfigFile.GetString(S_CARLA_SERVER, TEXT("ROS2LidarQos"), Settings.ROS2LidarQos);
    ConfigFile.GetString(S_CARLA_SERVER, TEXT("ROS2ImuQos"), Settings.ROS2ImuQos);
    // tier4: paced IMU publish (see UCarlaSettings).
    ConfigFile.GetString(S_CARLA_SERVER, TEXT("ROS2ImuPacing"), Settings.ROS2ImuPacing);
    // tier4: MGRS projection ellipsoid (see UCarlaSettings).
    ConfigFile.GetString(S_CARLA_SERVER, TEXT("AutowareEllipsoid"), Settings.AutowareEllipsoid);
  }
  ConfigFile.GetBool(S_CARLA_SERVER, TEXT("SynchronousMode"), Settings.bSynchronousMode);
  ConfigFile.GetBool(S_CARLA_SERVER, TEXT("DisableRendering"), Settings.bDisableRendering);
  // QualitySettings.
  FString sQualityLevel;
  ConfigFile.GetString(S_CARLA_QUALITYSETTINGS, TEXT("QualityLevel"), sQualityLevel);
  Settings.SetQualityLevel(QualityLevelFromString(sQualityLevel));
}

static bool GetSettingsFilePathFromCommandLine(FString &Value)
{
  if (FParse::Value(FCommandLine::Get(), TEXT("-carla-settings="), Value))
  {
    if (FPaths::IsRelative(Value))
    {
      Value = FPaths::ConvertRelativePathToFull(FPaths::LaunchDir(), Value);
    }
    return true;
  }
  return false;
}

// =============================================================================
// -- UCarlaSettings -----------------------------------------------------------
// =============================================================================

void UCarlaSettings::LoadSettings()
{
  CurrentFileName = TEXT("");
  // Load settings from project Config folder if present.
  LoadSettingsFromFile(FPaths::Combine(FPaths::ProjectConfigDir(), TEXT("CarlaSettings.ini")), false);
  // Load settings given by command-line arg if provided.
  {
    FString FilePath;
    if (GetSettingsFilePathFromCommandLine(FilePath))
    {
      LoadSettingsFromFile(FilePath, true);
    }
  }
  // Override settings from command-line.
  {
    uint32 Value;
    if (FParse::Value(FCommandLine::Get(), TEXT("-world-port="), Value) ||
        FParse::Value(FCommandLine::Get(), TEXT("-carla-port="), Value) ||
        FParse::Value(FCommandLine::Get(), TEXT("-carla-rpc-port="), Value) ||
        FParse::Value(FCommandLine::Get(), TEXT("-carla-world-port="), Value))
    {
      RPCPort = Value;
      StreamingPort = Value + 1u;
      SecondaryPort = Value + 2u;
    }
    if (FParse::Value(FCommandLine::Get(), TEXT("-carla-streaming-port="), Value))
    {
      StreamingPort = Value;
    }
    if (FParse::Value(FCommandLine::Get(), TEXT("-carla-secondary-port="), Value))
    {
      SecondaryPort = Value;
    }
    FString Tmp;
    if (FParse::Value(FCommandLine::Get(), TEXT("-carla-primary-host="), Tmp))
    {
      PrimaryIP = TCHAR_TO_UTF8(*Tmp);
    }
    if (FParse::Value(FCommandLine::Get(), TEXT("-carla-primary-port="), Value))
    {
      PrimaryPort = Value;
    }
    FString StringQualityLevel;
    if (FParse::Value(FCommandLine::Get(), TEXT("-quality-level="), StringQualityLevel))
    {
      QualityLevel = QualityLevelFromString(StringQualityLevel, EQualityLevel::Epic);
    }
    if (FParse::Param(FCommandLine::Get(), TEXT("-no-rendering")))
    {
      bDisableRendering = true;
    }
    // FParse::Param only matches single-dash switches; also accept the
    // historically documented "--ros2" spelling so it does not silently no-op.
    if (FParse::Param(FCommandLine::Get(), TEXT("-ros2")) ||
        FCString::Strifind(FCommandLine::Get(), TEXT("--ros2")) != nullptr)
    {
      ROS2 = true;
    }
    FString RmwValue;
    if (FParse::Value(FCommandLine::Get(), TEXT("-rmw="), RmwValue))
    {
      RmwName = RmwValue.ToLower();
    }
    FString CameraImageTopicValue;
    if (FParse::Value(FCommandLine::Get(), TEXT("-ros2-camera-image-topic="), CameraImageTopicValue))
    {
      ROS2CameraImageTopic = CameraImageTopicValue;
    }
    // The key=value QoS form is comma separated: read past the commas that
    // FParse::Value treats as the end of a value by default.
    FString QosValue;
    if (FParse::Value(FCommandLine::Get(), TEXT("-ros2-camera-qos="), QosValue, false))
    {
      ROS2CameraQos = QosValue;
    }
    if (FParse::Value(FCommandLine::Get(), TEXT("-ros2-lidar-qos="), QosValue, false))
    {
      ROS2LidarQos = QosValue;
    }
    if (FParse::Value(FCommandLine::Get(), TEXT("-ros2-imu-qos="), QosValue, false))
    {
      ROS2ImuQos = QosValue;
    }
    FString PacingValue;
    if (FParse::Value(FCommandLine::Get(), TEXT("-ros2-imu-pacing="), PacingValue))
    {
      ROS2ImuPacing = PacingValue;
    }
    // -ros2-stamp-clock=sim|wall and its tuning switches. Every switch with
    // this prefix is collected (an unknown one is an error, not silently
    // ignored) and validated here; FCarlaEngine stops at start if
    // ROS2StampClockError is set.
    {
      ROS2StampClockArgs.Reset();
      std::vector<std::string> StampArgs;
      const TCHAR *Stream = FCommandLine::Get();
      FString Token;
      while (FParse::Token(Stream, Token, false))
      {
        if (Token.StartsWith(TEXT("-ros2-stamp-"), ESearchCase::CaseSensitive))
        {
          ROS2StampClockArgs.Add(Token);
          StampArgs.emplace_back(TCHAR_TO_UTF8(*Token));
        }
      }
      ROS2StampClockError.Reset();
#if defined(WITH_ROS2)
      std::string StampError;
      if (!carla::ros2::ParseStampClockArgs(StampArgs, &StampError, nullptr))
      {
        ROS2StampClockError = UTF8_TO_TCHAR(StampError.c_str());
      }
#else
      // Without ROS 2 there are no stamps to map: only sim mode exists. Any
      // other -ros2-stamp-clock value (wall, a typo, another case such as
      // SIM) or the switch without a value is refused, as the parser of the
      // ROS 2 build does. FString's == ignores case: compare case sensitively.
      for (const FString &Arg : ROS2StampClockArgs)
      {
        const bool bClockSwitch =
            Arg.Equals(TEXT("-ros2-stamp-clock"), ESearchCase::CaseSensitive) ||
            Arg.StartsWith(TEXT("-ros2-stamp-clock="), ESearchCase::CaseSensitive);
        if (bClockSwitch && !Arg.Equals(TEXT("-ros2-stamp-clock=sim"), ESearchCase::CaseSensitive))
        {
          ROS2StampClockError = Arg + TEXT(": only sim is available in a build without ROS 2");
          break;
        }
      }
#endif
    }
    FString EllipsoidValue;
    if (FParse::Value(FCommandLine::Get(), TEXT("-autoware-ellipsoid="), EllipsoidValue))
    {
      AutowareEllipsoid = EllipsoidValue.ToLower();
    }
    int32 DomainIdValue;
    if (FParse::Value(FCommandLine::Get(), TEXT("-ros-domain-id="), DomainIdValue))
    {
      ROS2DomainId = DomainIdValue;
    }
  }
}

void UCarlaSettings::LoadSettingsFromString(const FString &INIFileContents)
{
  UE_LOG(LogCarla, Log, TEXT("Loading CARLA settings from string"));
  FIniFile ConfigFile;
  CurrentFileName = TEXT("<string-provided-by-client>");
  ConfigFile.ProcessInputFileContents(INIFileContents, CurrentFileName);
  constexpr bool bLoadCarlaServerSection = false;
  LoadSettingsFromConfig(ConfigFile, *this, bLoadCarlaServerSection);
}

void UCarlaSettings::LogSettings() const
{
  auto EnabledDisabled = [](bool bValue) { return (bValue ? TEXT("Enabled") : TEXT("Disabled")); };
  UE_LOG(LogCarla, Log,
      TEXT("== CARLA Settings =============================================================="));
  UE_LOG(LogCarla, Log, TEXT("Last settings file loaded: %s"), *CurrentFileName);
  UE_LOG(LogCarla, Log, TEXT("[%s]"), S_CARLA_SERVER);
  UE_LOG(LogCarla, Log, TEXT("RPC Port = %d"), RPCPort);
  UE_LOG(LogCarla, Log, TEXT("Streaming Port = %d"), StreamingPort);
  UE_LOG(LogCarla, Log, TEXT("Secondary Port = %d"), SecondaryPort);
  UE_LOG(LogCarla, Log, TEXT("Synchronous Mode = %s"), EnabledDisabled(bSynchronousMode));
  UE_LOG(LogCarla, Log, TEXT("Rendering = %s"), EnabledDisabled(!bDisableRendering));
  UE_LOG(LogCarla, Log, TEXT("[%s]"), S_CARLA_QUALITYSETTINGS);
  UE_LOG(LogCarla, Log, TEXT("Quality Level = %s"), *QualityLevelToString(QualityLevel));
  UE_LOG(LogCarla, Log,
      TEXT("================================================================================"));
}

#undef S_CARLA_QUALITYSETTINGS
#undef S_CARLA_SERVER

void UCarlaSettings::LoadSettingsFromFile(const FString &FilePath, const bool bLogOnFailure)
{
  if (FPaths::FileExists(FilePath))
  {
    UE_LOG(LogCarla, Log, TEXT("Loading CARLA settings from \"%s\""), *FilePath);
    const FIniFile ConfigFile(FilePath);
    constexpr bool bLoadCarlaServerSection = true;
    LoadSettingsFromConfig(ConfigFile, *this, bLoadCarlaServerSection);
    CurrentFileName = FilePath;
  }
  else if (bLogOnFailure)
  {
    UE_LOG(LogCarla, Error, TEXT("Unable to find settings file \"%s\""), *FilePath);
  }
}
