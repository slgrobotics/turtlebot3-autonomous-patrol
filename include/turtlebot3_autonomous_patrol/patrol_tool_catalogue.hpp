#pragma once

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <map>
#include <memory>
#include <spawn.h>
#include <sstream>
#include <signal.h>
#include <utility>
#include <vector>
#include <stdexcept>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

#include <ament_index_cpp/get_package_prefix.hpp>
#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

extern char** environ;

class PatrolToolCatalogue
{
  using Json = nlohmann::json;

  struct Tool
  {
    YAML::Node descriptor;
    std::string executable;
  };

public:
  struct Invocation
  {
    std::string executable;
    std::string name;
    std::string task_yaml;
    bool controls_motion;
  };

  std::string yaml;
  std::string diagnostic;

  void load(const std::string& tasks_file)
  {
    const auto generated = YAML::Load(generate());
    const auto entries = generated["mcp"];
    if (!entries.IsSequence())
    {
      throw std::runtime_error("generator must return an mcp list");
    }

    YAML::Node stops;
    if (!tasks_file.empty())
    {
      stops = YAML::LoadFile(tasks_file)["stops"];
    }
    YAML::Node visible(YAML::NodeType::Sequence);
    for (const auto& source : entries)
    {
      const auto entry = YAML::Clone(source);
      const auto name = entry["tool"].as<std::string>();
      const auto command = entry["executable"].as<std::string>();
      std::istringstream words(command);
      std::string package, executable, extra;
      if (name.empty() || !(words >> package >> executable) || (words >> extra) ||
          !component(package) || !component(executable))
      {
        throw std::runtime_error("invalid patrol tool or executable: " + name);
      }
      const auto parameters = entry["parameters"];
      if (!parameters.IsMap())
      {
        throw std::runtime_error("tool parameters must be a mapping: " + name);
      }
      const auto preset = find_preset(stops, command, parameters);
      if (entry["configured_only"].as<bool>(false) && !preset.IsDefined())
      {
        continue;
      }
      const auto required = entry["required"].as<std::vector<std::string>>(std::vector<std::string>{});
      bool available = true;
      for (const auto& pair : parameters)
      {
        const auto key = pair.first.as<std::string>();
        auto field = parameters[key];
        if (field["from_task"].as<bool>(false))
        {
          if (preset.IsDefined() && preset[key])
          {
            const YAML::Node value = preset[key];
            if (field["path"].as<bool>(false) && !value.IsNull())
            {
              const auto raw = value.as<std::string>();
              field["value"] = raw.empty() || raw.front() == '~' ||
                std::filesystem::path(raw).is_absolute() ? raw :
                (std::filesystem::absolute(tasks_file).parent_path() / raw).string();
            }
            else
            {
              field["value"] = YAML::Clone(value);
            }
          }
          else if (field["default"])
          {
            field["value"] = YAML::Clone(field["default"]);
          }
          else if (std::find(required.begin(), required.end(), key) != required.end())
          {
            available = false;
          }
          field.remove("default");
          field.remove("from_task");
          field.remove("path");
        }
        if (field["value"])
        {
          validate(scalar(field["value"], field["type"]), field, key);
        }
      }
      if (!available)
      {
        continue;
      }
      if (!tools_.emplace(name, Tool{entry, resolve(package, executable)}).second)
      {
        throw std::runtime_error("duplicate patrol tool: " + name);
      }
      visible.push_back(entry);
    }
    YAML::Node result;
    result["mcp"] = visible;
    yaml = YAML::Dump(result);
  }

  std::vector<std::pair<std::string, std::string>> tool_descriptions() const
  {
    std::vector<std::pair<std::string, std::string>> descriptions;
    descriptions.reserve(tools_.size());
    for (const auto& [name, tool] : tools_)
    {
      descriptions.emplace_back(name, tool.descriptor["description"].as<std::string>(""));
    }
    return descriptions;
  }

  Invocation invocation(const std::string& tool_name, const std::string& arguments) const
  {
    const auto found = tools_.find(tool_name);
    if (found == tools_.end())
    {
      throw std::runtime_error("unknown or unavailable patrol tool: " + tool_name);
    }
    if (arguments.size() > 65536)
    {
      throw std::runtime_error("tool arguments exceed 64 KiB");
    }
    const auto args = Json::parse(arguments.empty() ? "{}" : arguments);
    if (!args.is_object())
    {
      throw std::runtime_error("tool arguments must be a JSON object");
    }
    const auto& tool = found->second;
    const auto parameters = tool.descriptor["parameters"];
    for (auto it = args.begin(); it != args.end(); ++it)
    {
      const auto field = parameters[it.key()];
      if (!field || field["value"])
      {
        throw std::runtime_error("unknown or fixed parameter: " + it.key());
      }
    }
    const auto required = tool.descriptor["required"].as<std::vector<std::string>>(
      std::vector<std::string>{});
    Json task = {{"name", tool_name}};
    for (const auto& pair : parameters)
    {
      const auto key = pair.first.as<std::string>();
      const auto field = pair.second;
      const auto supplied = args.find(key);
      const auto fallback = field["value"] ? field["value"] : field["default"];
      if (supplied == args.end() && !fallback)
      {
        if (std::find(required.begin(), required.end(), key) != required.end())
        {
          throw std::runtime_error("missing required parameter: " + key);
        }
        continue;
      }
      const Json value = supplied != args.end() ? *supplied : scalar(fallback, field["type"]);
      validate(value, field, key);
      task[key] = value;
    }
    // JSON is accepted by the task YAML reader and preserves quoted scalar strings.
    const Json document = {{"stops", {{"mcp_task", Json::array({task})}}}};
    return {tool.executable, tool_name, document.dump(),
            tool.descriptor["controls_motion"].as<bool>(true)};
  }

private:
  static bool component(const std::string& name)
  {
    return !name.empty() && name != "." && name != ".." &&
      name.find_first_of("/\\") == std::string::npos;
  }

  static std::string resolve(const std::string& package, const std::string& executable)
  {
    std::filesystem::path prefix;
    ament_index_cpp::get_package_prefix(package, prefix);
    const auto path = prefix / "lib" / package / executable;
    if (!std::filesystem::is_regular_file(path) || ::access(path.c_str(), X_OK) != 0)
    {
      throw std::runtime_error("executable is not available: " + path.string());
    }
    return path;
  }

  static std::string generate()
  {
    auto executable = resolve("articubot_one", "mcp_yaml_generator.sh");
    const auto close = [](FILE* file) { ::fclose(file); };
    const std::unique_ptr<FILE, decltype(close)> output(::tmpfile(), close);
    if (!output)
    {
      throw std::runtime_error("cannot create a temporary catalogue output");
    }
    posix_spawn_file_actions_t files;
    if (posix_spawn_file_actions_init(&files) != 0)
    {
      throw std::runtime_error("cannot initialize generator process");
    }
    int error = posix_spawn_file_actions_adddup2(&files, ::fileno(output.get()), STDOUT_FILENO);
    pid_t pid = -1;
    char* argv[] = {executable.data(), nullptr};
    if (error == 0)
    {
      error = posix_spawn(&pid, executable.c_str(), &files, nullptr, argv, environ);
    }
    posix_spawn_file_actions_destroy(&files);
    if (error != 0)
    {
      throw std::runtime_error("cannot start catalogue generator");
    }

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    int status = 0;
    for (;;)
    {
      const auto result = ::waitpid(pid, &status, WNOHANG);
      if (result == pid)
      {
        break;
      }
      if (result < 0 && errno != EINTR)
      {
        throw std::runtime_error("cannot wait for catalogue generator");
      }
      if (std::chrono::steady_clock::now() >= deadline)
      {
        ::kill(pid, SIGKILL);
        while (::waitpid(pid, nullptr, 0) < 0 && errno == EINTR) {}
        throw std::runtime_error("catalogue generator timed out");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
    {
      throw std::runtime_error("catalogue generator failed");
    }
    ::rewind(output.get());
    std::string bytes(262145, '\0');
    const auto count = ::fread(bytes.data(), 1, bytes.size(), output.get());
    if (::ferror(output.get()) || count == bytes.size())
    {
      throw std::runtime_error("cannot read catalogue or it exceeds 256 KiB");
    }
    bytes.resize(count);
    return bytes;
  }

  static YAML::Node find_preset(const YAML::Node& stops, const std::string& executable,
                                const YAML::Node& parameters)
  {
    if (stops.IsMap())
    {
      for (const auto& stop : stops)
      {
        const auto configured = stop.second;
        const std::vector<YAML::Node> tasks = configured.IsSequence() ?
          configured.as<std::vector<YAML::Node>>() : std::vector<YAML::Node>{configured};
        for (const auto& task : tasks)
        {
          if (!task.IsMap() || task["executable"].as<std::string>("") != executable)
          {
            continue;
          }
          bool match = true;
          for (const auto& pair : parameters)
          {
            const auto key = pair.first.as<std::string>();
            const auto field = pair.second;
            if (const auto fixed = field["value"])
            {
              const auto value = task[key];
              if (value ? scalar(value, field["type"]) != scalar(fixed, field["type"])
                        : ((key == "stub" && fixed.as<bool>()) ||
                           (key == "backend" && fixed.as<std::string>() != "espeak-ng")))
              {
                match = false;
                break;
              }
            }
          }
          if (match)
          {
            return task;
          }
        }
      }
    }
    return YAML::Node(YAML::NodeType::Undefined);
  }

  static bool has_type(const YAML::Node& type, const std::string& name)
  {
    if (type.IsScalar())
    {
      return type.as<std::string>() == name;
    }
    for (const auto& option : type)
    {
      if (option.as<std::string>() == name)
      {
        return true;
      }
    }
    return false;
  }

  static Json scalar(const YAML::Node& value, const YAML::Node& type)
  {
    if (value.IsNull()) return nullptr;
    if (has_type(type, "string")) return value.as<std::string>();
    if (has_type(type, "boolean")) return value.as<bool>();
    if (has_type(type, "integer")) return value.as<std::int64_t>();
    if (has_type(type, "number")) return value.as<double>();
    throw std::runtime_error("unsupported parameter type");
  }

  static void validate(const Json& value, const YAML::Node& field, const std::string& key)
  {
    const auto type = field["type"];
    const bool matches = (value.is_null() && has_type(type, "null")) ||
      (value.is_string() && has_type(type, "string")) ||
      (value.is_boolean() && has_type(type, "boolean")) ||
      (value.is_number_integer() && has_type(type, "integer")) ||
      (value.is_number() && has_type(type, "number"));
    if (!matches)
    {
      throw std::runtime_error("wrong type for parameter: " + key);
    }
    if (value.is_string())
    {
      const auto text = value.get<std::string>();
      if (text.find('\0') != std::string::npos ||
          text.size() < field["minLength"].as<std::size_t>(0) ||
          text.size() > field["maxLength"].as<std::size_t>(65536))
      {
        throw std::runtime_error("invalid string parameter: " + key);
      }
    }
    if (value.is_number())
    {
      const auto n = value.get<double>();
      if (!std::isfinite(n) ||
          (field["minimum"] && n < field["minimum"].as<double>()) ||
          (field["maximum"] && n > field["maximum"].as<double>()) ||
          (field["exclusiveMinimum"] && n <= field["exclusiveMinimum"].as<double>()) ||
          (field["exclusiveMaximum"] && n >= field["exclusiveMaximum"].as<double>()))
      {
        throw std::runtime_error("out-of-range parameter: " + key);
      }
    }
    if (field["enum"])
    {
      bool found = false;
      for (const auto& choice : field["enum"])
      {
        found = found || value == scalar(choice, type);
      }
      if (!found)
      {
        throw std::runtime_error("invalid choice for parameter: " + key);
      }
    }
    if (field["const"] && value != scalar(field["const"], type))
    {
      throw std::runtime_error("invalid fixed input for parameter: " + key);
    }
    if (field["not"] && field["not"]["const"] && value == scalar(field["not"]["const"], type))
    {
      throw std::runtime_error("excluded value for parameter: " + key);
    }
  }

  std::map<std::string, Tool> tools_;
};
