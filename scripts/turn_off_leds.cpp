#include <iostream>
#include <gpiod.hpp>
#include "../src/constants.hpp"

int main() {
    std::cout << "[INFO] Turning off LEDS" << std::endl;
    
    auto request = gpiod::chip(Constants::GPIO_CHIP_NAME)
        .prepare_request()
        .set_consumer("LEDTurnerOffer")
        .add_line_settings(
            Constants::LED1_PIN,
            gpiod::line_settings()
                .set_direction(gpiod::line::direction::OUTPUT)
                .set_output_value(gpiod::line::value::INACTIVE)
        )
        .add_line_settings(
            Constants::LED2_PIN,
            gpiod::line_settings()
                .set_direction(gpiod::line::direction::OUTPUT)
                .set_output_value(gpiod::line::value::INACTIVE)
        )
        .add_line_settings(
            Constants::LED3_PIN,
            gpiod::line_settings()
                .set_direction(gpiod::line::direction::OUTPUT)
                .set_output_value(gpiod::line::value::INACTIVE)
        )
        .do_request();
    
    request.set_value(Constants::LED1_PIN, gpiod::line::value::INACTIVE);
    request.set_value(Constants::LED2_PIN, gpiod::line::value::INACTIVE);
    request.set_value(Constants::LED3_PIN, gpiod::line::value::INACTIVE);
    
    return 0;
}
