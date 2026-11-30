#include "esphome/core/log.h"
#include "power.h"

namespace esphome
{
    namespace philips_coffee_machine
    {
        namespace philips_power_switch
        {

            static const char *TAG = "philips_power_switch";

            void Power::setup()
            {
            }

            void Power::loop()
            {
                // Second half of a power trip: restore the pin after the trip delay (non-blocking)
                if (tripping_)
                {
                    if (millis() - trip_start_ >= power_trip_delay_)
                    {
                        power_pin_->digital_write(*initial_state_);
                        tripping_ = false;
                        last_power_trip_ = millis();
                        power_trip_count_++;
                        ESP_LOGI(TAG, "Power trip %u END (pin -> %d) after %ums", (unsigned)power_trip_count_,
                                 (int)*initial_state_, (unsigned)(millis() - trip_start_));
                    }
                    return;
                }

                // Only trip once the queued power messages have actually been sent
                if (should_power_trip_ && !mainboard_uart_->pending() &&
                    millis() - last_power_trip_ > power_trip_delay_ + POWER_TRIP_RETRY_DELAY)
                {
                    if (power_trip_count_ >= MAX_POWER_TRIP_COUNT)
                    {
                        should_power_trip_ = false;
                        ESP_LOGE(TAG, "Power tripping display failed!");
                        return;
                    }

                    // Perform power trip (invert state, restored after power_trip_delay_)
                    power_pin_->digital_write(!(*initial_state_));
                    trip_start_ = millis();
                    tripping_ = true;
                    ESP_LOGI(TAG, "Power trip %u START (pin -> %d), %ums after write_state", (unsigned)(power_trip_count_ + 1),
                             (int)!(*initial_state_), (unsigned)(millis() - write_state_at_));
                }
            }

            void Power::write_state(bool state)
            {
                write_state_at_ = millis();
                ESP_LOGI(TAG, "write_state(%s) repetitions=%u queue_pending=%d", state ? "ON" : "OFF",
                         (unsigned)power_message_repetitions_, (int)mainboard_uart_->pending());
                if (state)
                {
                    // Send pre-power on message
                    for (unsigned int i = 0; i <= power_message_repetitions_; i++)
                        mainboard_uart_->write_array(command_pre_power_on);

                    // Send power on message
                    if (cleaning_)
                    {
                        // Send power on command with cleaning
                        for (unsigned int i = 0; i <= power_message_repetitions_; i++)
                            mainboard_uart_->write_array(command_power_with_cleaning);
                    }
                    else
                    {
                        // Send power on command without cleaning
                        for (unsigned int i = 0; i <= power_message_repetitions_; i++)
                            mainboard_uart_->write_array(command_power_without_cleaning);
                    }

                    // Perform power trip in component loop
                    should_power_trip_ = true;
                    power_trip_count_ = 0;
                    ESP_LOGI(TAG, "Power-on messages queued (%u entries), trip will follow once sent",
                             (unsigned)mainboard_uart_->size());
                }
                else
                {
                    // Send power off message
                    for (unsigned int i = 0; i <= power_message_repetitions_; i++)
                        mainboard_uart_->write_array(command_power_off);
                    mainboard_uart_->flush();
                }

                // The state will be published once the display starts sending messages
            }

            void Power::dump_config()
            {
                ESP_LOGCONFIG(TAG, "Philips Coffee Machine Power Switch");
            }

            void Power::update_state(bool state)
            {
                if (this->state != state)
                {
                    // Stop further power trips after successfully tripping
                    if (state && should_power_trip_)
                    {
                        ESP_LOGI(TAG, "Display answered after %i power trip(s), %ums after write_state", power_trip_count_,
                                 (unsigned)(millis() - write_state_at_));
                        should_power_trip_ = false;
                        power_trip_count_ = 0;
                    }

                    ESP_LOGI(TAG, "Power state -> %s", state ? "ON" : "OFF");
                    publish_state(state);
                }
            }

        } // namespace philips_power_switch
    }     // namespace philips_coffee_machine
} // namespace esphome