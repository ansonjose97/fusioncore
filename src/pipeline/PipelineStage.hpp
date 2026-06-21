#pragma once

#include <atomic>
#include <string>

namespace fusioncore::pipeline {

// Base class for a named pipeline stage. Each stage runs in its own thread.
class PipelineStage {
public:
    explicit PipelineStage(std::string name) : name_(std::move(name)) {}
    virtual ~PipelineStage() = default;

    // Called once per thread — run the stage loop until running becomes false
    virtual void run(std::atomic<bool>& running) = 0;

    const std::string& name() const { return name_; }

private:
    std::string name_;
};

}  // namespace fusioncore::pipeline
