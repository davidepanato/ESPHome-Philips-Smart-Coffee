#include "esphome/core/log.h"
#include "philips_coffee_machine.h"

#define MAINBOARD_BUFFER_SIZE size_t(19)

namespace esphome
{
    namespace philips_coffee_machine
    {

        static const char *TAG = "philips_coffee_machine";

        void PhilipsCoffeeMachine::setup()
        {
            power_pin_->setup();
            power_pin_->pin_mode(gpio::FLAG_OUTPUT);
            power_pin_->digital_write(initial_pin_state_);
        }

        void PhilipsCoffeeMachine::loop()
        {
            uint8_t buffer[64];
            const uint32_t now = millis();

            // Pipe display to mainboard (byte-exact; only bytes that were really read are forwarded)
            int available = display_uart_.available();
            while (available > 0)
            {
                size_t size = std::min(size_t(available), sizeof(buffer));
                if (!display_uart_.read_array(buffer, size))
                    break;

                // Check if a action button is currently performing a long press
                bool long_pressing = false;
#ifdef USE_BUTTON
                for (philips_action_button::ActionButton *button : action_buttons_)
                {
                    if (button->is_long_pressing())
                    {
                        long_pressing = true;
                        break;
                    }
                }
#endif

                // Drop messages if button long-press is currently injecting messages
                if (!long_pressing)
                    mainboard_uart_.write_array(buffer, size);
                if (millis() - last_message_from_display_time_ > 2000)
                    ESP_LOGI(TAG, "Display traffic resumed (%u bytes after %ums of silence)", (unsigned)size,
                             (unsigned)(millis() - last_message_from_display_time_));
                last_message_from_display_time_ = millis();
                available = display_uart_.available();
            }

            // Pipe mainboard to display (byte-exact) while following the frame structure on the side.
            // Nothing is ever written to the display that was not read from the mainboard.
            if (frame_len_ > 0 && now - last_mainboard_byte_time_ > 20)
            {
                // A frame stopped half way: drop it instead of gluing it to the next one
                partial_frames_++;
                frame_len_ = 0;
            }
            available = mainboard_uart_.available();
            while (available > 0)
            {
                size_t size = std::min(size_t(available), sizeof(buffer));
                if (!mainboard_uart_.read_array(buffer, size))
                    break;
                display_uart_.write_array(buffer, size);
                last_mainboard_byte_time_ = millis();
                for (size_t i = 0; i < size; i++)
                    process_mainboard_byte_(buffer[i]);
                available = mainboard_uart_.available();
            }

            // Send injected messages (buttons, power) only while the display is silent
            tx_queue_.process(millis() - last_message_from_display_time_ > 3);

            // Report anything unexpected at most once per minute
            if (millis() - stats_logged_at_ > 60000)
            {
                stats_logged_at_ = millis();
                if (bad_frames_ || resync_bytes_ || partial_frames_ || tx_queue_.dropped())
                    ESP_LOGW(TAG, "Bridge stats: bad_checksum=%u resync_bytes=%u partial_frames=%u tx_dropped=%u",
                             (unsigned)bad_frames_, (unsigned)resync_bytes_, (unsigned)partial_frames_,
                             (unsigned)tx_queue_.dropped());
            }

            // Publish power state if required as long as the display is requesting messages
            if (millis() - last_message_from_display_time_ > POWER_STATE_TIMEOUT)
            {
#ifdef USE_SWITCH
                // Update power switches
                for (philips_power_switch::Power *power_switch : power_switches_)
                    power_switch->update_state(false);
#endif

#ifdef USE_TEXT_SENSOR
                // Update status sensors
                for (philips_status_sensor::StatusSensor *status_sensor : status_sensors_)
                    status_sensor->set_state_off();
#endif
            }
            else
            {
#ifdef USE_SWITCH
                // Update power switches
                for (philips_power_switch::Power *power_switch : power_switches_)
                    power_switch->update_state(true);
#endif
            }

        }

        void PhilipsCoffeeMachine::process_mainboard_byte_(uint8_t byte)
        {
            if (frame_len_ == 0)
            {
                if (byte == message_header[0])
                    frame_[frame_len_++] = byte;
                else
                    resync_bytes_++;
                return;
            }
            if (frame_len_ == 1 && byte != message_header[1])
            {
                // Not a header: this byte may itself start a header
                resync_bytes_++;
                frame_len_ = 0;
                if (byte == message_header[0])
                    frame_[frame_len_++] = byte;
                return;
            }
            frame_[frame_len_++] = byte;
            if (frame_len_ == MAINBOARD_BUFFER_SIZE)
            {
                process_frame_();
                frame_len_ = 0;
            }
        }

        void PhilipsCoffeeMachine::process_frame_()
        {
            // Only process messages carrying a valid checksum
            if (!verify_checksum(frame_, MAINBOARD_BUFFER_SIZE))
            {
                bad_frames_++;
                return;
            }
            if (millis() - last_message_from_mainboard_time_ > 2000)
                ESP_LOGI(TAG, "Valid mainboard frame after %ums of silence", (unsigned)(millis() - last_message_from_mainboard_time_));
            last_message_from_mainboard_time_ = millis();
#ifdef USE_TEXT_SENSOR
            // Update status sensors
            for (philips_status_sensor::StatusSensor *status_sensor : status_sensors_)
                status_sensor->update_status(frame_);

#ifdef USE_NUMBER
            // Update beverage settings
            for (philips_beverage_setting::BeverageSetting *beverage_setting : beverage_settings_)
                beverage_setting->update_status(frame_);
#endif
#endif
        }

        void PhilipsCoffeeMachine::dump_config()
        {
            ESP_LOGCONFIG(TAG, "Philips Coffee Machine");
        }

    } // namespace philips_coffee_machine
} // namespace esphome