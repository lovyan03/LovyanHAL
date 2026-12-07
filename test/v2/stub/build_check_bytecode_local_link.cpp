// SPDX-License-Identifier: MIT
// Link-smoke fixture: verifies that local-only bytecode consumers link and run
// cleanly without compiling LHAL_v2_remote.cpp.

#include <LovyanHAL.hpp>
#include <lhal/hal/v2/bytecode/bytecode_constexpr.hpp>

int main()
{
    namespace bc  = lhal::v2::bytecode;
    namespace bcx = lhal::v2::bytecode::cx;

    uint8_t buf[64]{};
    lhal::v2::data::MemorySink sink{buf, sizeof(buf)};
    bc::BytecodeEncoder enc{sink};
    (void)enc.delayMs(1);
    (void)enc.delayUs(10);
    (void)enc.end();

    bc::BytecodeRunner runner;
    runner.setDelayFn([](uint32_t) {});
    runner.setDelayUsFn([](uint32_t) {});
    auto r = runner.run(lhal::v2::data::ConstDataSpan{buf, sink.written()});
    if (!r.has_value()) {
        return 1;
    }

    static constexpr auto kScript = bcx::makeScript(bcx::delayMs<5>(), bcx::delayUs<20>());
    bc::BytecodeExecution exec;
    runner.start(exec, kScript.span());
    auto s1 = runner.step(exec, 0);
    if (s1.state != bc::StepState::Pending || s1.wait_us != 5000u) {
        return 2;
    }
    auto s2 = runner.step(exec, 5000u);
    if (s2.state != bc::StepState::Pending || s2.wait_us != 20u) {
        return 3;
    }
    auto s3 = runner.step(exec, 5020u);
    return s3.state == bc::StepState::Done ? 0 : 4;
}
