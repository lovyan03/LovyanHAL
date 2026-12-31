// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_SPI_SPI_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_SPI_SPI_HPP

#include "../../../../../hal/bus/bus.hpp"
#include "../../../../../hal/bus/hal_backend.hpp"
#include "../../../../../hal/bus/portable_factory.hpp"
#include "../../../../../hal/spi/spi.hpp"

#if __has_include(<Arduino.h>)
#include <Arduino.h>
#include <SPI.h>
#endif

#if defined(ARDUINO)

namespace lhal::v2::spi {

// SPI bus that delegates byte transfers to an Arduino SPIClass instance.
// CS and D/C are still driven by LHAL so the shared
// MasterAccessor command/data transaction semantics stay identical across
// variants.
class Bus_arduino : public spi::IBus {
public:
    ~Bus_arduino() override
    {
        (void)teardown();
    }

    result_t<void> close(void)
    {
        return spi::IBus::close();
    }

    result_t<void> init(const IBusConfig& config);
    /*! @brief The object `init(config)` begins: the framework's default instance, or none when the
               core was built without it (see `bus::portableNativeIdentity`). */
    static bus::NativeIdentity portableNativeIdentity(const IBusConfig& config);
    result_t<void> init(const IBusConfig& config, native::Borrowed<::SPIClass> policy);

    types::backend_kind_t backendKind(void) const override
    {
        return types::backend_kind_t::Hardware;
    }
    const char* backendName(void) const override
    {
        return "arduino";
    }
    bus::BusCapabilities capabilities(void) const override
    {
        return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
            .enable(bus::BusFeature::MasterTransfer)
            .enable(bus::BusFeature::Transmit, supportsTransmit())
            .enable(bus::BusFeature::Receive, supportsReceive())
            .enable(bus::BusFeature::FullDuplex, supportsTransmit() && supportsReceive())
            .build();
    }

    ::SPIClass* nativeHandle() const
    {
        return _spi;
    }

private:
    bool usesDefaultPins(void) const
    {
        return _config.pin_clk < 0 && _config.pin_mosi < 0 && _config.pin_miso < 0;
    }
    bool supportsTransmit(void) const
    {
        return usesDefaultPins() || _config.pin_mosi >= 0;
    }
    bool supportsReceive(void) const
    {
        return usesDefaultPins() || _config.pin_miso >= 0;
    }

    template <class Policy>
    friend struct NativeProvider;

    result_t<void> adoptBorrowedNative(::SPIClass& spi, const IBusConfig& config);
    result_t<void> teardown(void);

protected:
    bus::CloseOutcome closeBackend(void) override;
    result_t<void> beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;
    result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;
    // Tier-B (chunk) hooks: SPIClass is a synchronous vendor API, so the
    // base tier-A default drives the paired drain and owns the totals; this
    // backend supplies only the meta phases + pre-flight in begin and the
    // per-chunk vendor calls (spec/design/spi.md §backend 実装 seam).
    result_t<void> beginTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                        const spi::TransferDesc& desc, size_t tx_total, size_t rx_total) override;
    result_t<void> transferChunkBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                        data::ConstDataSpan tx_chunk, data::DataSpan rx_chunk) override;

private:
    ::SPIClass* _spi = nullptr;
    bool _owns_spi   = false;
    // Last accessor-level D/C pin switched to output (-1 = none yet);
    // avoids a pinMode call per transfer on the override path.
    types::gpio_number_t _last_acc_dc = -1;
};

inline result_t<std::unique_ptr<IBus>> makePortableBackend_arduino(const bus::LocalResourceContext& resources,
                                                                   const IBusConfig& config)
{
    return bus::makePortableBackend<IBus, Bus_arduino, IBusConfig>(resources, config);
}

template <>
struct NativeProvider<native::Borrowed<::SPIClass>> {
    static result_t<bus::BusHandleToken> acquire(bus::IHalBackend&, const IBusConfig&, native::Borrowed<::SPIClass>,
                                                 bool* created = nullptr);
};

}  // namespace lhal::v2::spi

#endif

#endif
