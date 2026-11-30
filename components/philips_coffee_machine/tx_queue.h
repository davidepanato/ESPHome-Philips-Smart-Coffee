#pragma once

#include <deque>
#include <vector>
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/components/uart/uart.h"

namespace esphome
{
    namespace philips_coffee_machine
    {
        /// @brief Maximum number of queued entries; further writes are dropped (and counted).
        static const size_t TX_QUEUE_MAX_ENTRIES = 96;
        /// @brief Maximum time a frame waits for a quiet bus before it is sent anyway.
        static const uint32_t TX_QUEUE_MAX_WAIT_MS = 200;
        /// @brief Maximum number of frames written in one loop iteration.
        static const size_t TX_QUEUE_MAX_BURST = 8;

        /**
         * @brief Queue for messages injected towards the mainboard.
         *
         * Injected messages must never land in the middle of a message that is being forwarded
         * from the display, otherwise the mainboard receives a corrupted frame. Components
         * therefore enqueue their messages here, and the controller only flushes the queue
         * while the display is silent. Waiting (between button presses) is expressed with
         * pause() instead of blocking the main loop with delay().
         */
        class TxQueue
        {
        public:
            void set_uart(uart::UARTDevice *uart) { uart_ = uart; }

            /// @brief Queues a complete message (drop-in replacement for UARTDevice::write_array).
            void write_array(const std::vector<uint8_t> &data)
            {
                if (items_.size() >= TX_QUEUE_MAX_ENTRIES)
                {
                    dropped_++;
                    return;
                }
                items_.push_back(Item{data, 0, millis()});
            }

            /// @brief Queues a pause: nothing queued after it is sent for `ms` milliseconds.
            void pause(uint32_t ms)
            {
                if (items_.size() >= TX_QUEUE_MAX_ENTRIES)
                {
                    dropped_++;
                    return;
                }
                items_.push_back(Item{{}, ms, millis()});
            }

            /// @brief No-op: kept so that callers written for UARTDevice keep compiling.
            void flush() {}

            /// @brief True while messages are waiting or were written a moment ago.
            bool pending() const
            {
                return !items_.empty() || (last_tx_ != 0 && millis() - last_tx_ < 10);
            }

            size_t size() const { return items_.size(); }

            uint32_t dropped() const { return dropped_; }

            /// @brief Sends queued messages if the bus is quiet. Call once per loop iteration.
            void process(bool bus_quiet)
            {
                const uint32_t now = millis();
                if (pause_active_)
                {
                    if ((int32_t)(now - pause_until_) < 0)
                        return;
                    pause_active_ = false;
                }

                size_t sent = 0;
                while (!items_.empty() && sent < TX_QUEUE_MAX_BURST)
                {
                    Item &item = items_.front();

                    if (item.pause_ms != 0)
                    {
                        pause_active_ = true;
                        pause_until_ = now + item.pause_ms;
                        items_.pop_front();
                        return;
                    }

                    if (!bus_quiet && now - item.queued_at < TX_QUEUE_MAX_WAIT_MS)
                        return;

                    uart_->write_array(item.data);
                    if (!first_logged_ && item.data.size() > 7)
                    {
                        first_logged_ = true;
                        ESP_LOGD("tx_queue", "tx frame (byte2=0x%02X, waited %ums, bus_quiet=%d, %u queued)", item.data[2],
                                 (unsigned)(now - item.queued_at), (int)bus_quiet, (unsigned)items_.size());
                    }
                    last_tx_ = now;
                    items_.pop_front();
                    sent++;
                }
                if (items_.empty())
                    first_logged_ = false;
            }

        private:
            struct Item
            {
                std::vector<uint8_t> data;
                uint32_t pause_ms;
                uint32_t queued_at;
            };

            uart::UARTDevice *uart_ = nullptr;
            std::deque<Item> items_;
            bool pause_active_ = false;
            uint32_t pause_until_ = 0;
            uint32_t last_tx_ = 0;
            uint32_t dropped_ = 0;
            bool first_logged_ = false;
        };

    } // namespace philips_coffee_machine
} // namespace esphome
