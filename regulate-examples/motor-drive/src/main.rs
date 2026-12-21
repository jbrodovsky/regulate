//! The motor drive on a Nucleo-F446RE.
//!
//! The blue button starts and stops the motor. The loop runs at 1 kHz: a timer counts the encoder,
//! the drive updates, and another timer makes the PWM for an H-bridge. Ten times a second a line
//! goes out on the board's USB serial port at 115200 baud. A watchdog restarts the chip, which
//! leaves the motor off, if the loop stops.
//!
//! Built for the host, the binary runs the same drive on a simulated motor and prints what the
//! firmware would.

#![cfg_attr(target_os = "none", no_std)]
#![cfg_attr(target_os = "none", no_main)]

/// The firmware: pins, timers, watchdog and serial port.
#[cfg(target_os = "none")]
mod target {
    use core::fmt::Write;
    use core::panic::PanicInfo;

    use cortex_m_rt::entry;
    use embassy_executor::Executor;
    use embassy_stm32::gpio::{Input, OutputType, Pull};
    use embassy_stm32::time::khz;
    use embassy_stm32::timer::low_level::CountingMode;
    use embassy_stm32::timer::qei::{self, Qei};
    use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
    use embassy_stm32::usart::{self, UartTx};
    use embassy_stm32::wdg::IndependentWatchdog;
    use embassy_time::{Duration, Ticker};
    use motor_drive::{Button, Drive, FULL_DUTY, Line};
    use static_cell::StaticCell;

    /// The watchdog restarts the chip after this long without a control period, in microseconds.
    const WATCHDOG_TIMEOUT: u32 = 20_000;
    /// One line of telemetry every this many periods.
    const LINE_EVERY: u32 = 100;

    /// A panic restarts the chip, which leaves the motor off.
    #[panic_handler]
    fn panic(_: &PanicInfo<'_>) -> ! {
        cortex_m::peripheral::SCB::sys_reset()
    }

    // --8<-- [start:firmware]
    /// Starts Embassy's executor, which sleeps the core between control periods.
    ///
    /// `#[embassy_executor::main]` writes this function for you. It is spelled out because the
    /// macro's output does not pass this workspace's lints.
    #[entry]
    fn main() -> ! {
        static EXECUTOR: StaticCell<Executor> = StaticCell::new();
        EXECUTOR.init(Executor::new()).run(|spawner| {
            if let Ok(task) = drive_motor() {
                spawner.spawn(task);
            }
        })
    }

    /// Measures, controls and reports, a thousand times a second.
    #[embassy_executor::task]
    async fn drive_motor() {
        let board = embassy_stm32::init(embassy_stm32::Config::default());

        // The bridge's two inputs, on D12 (PA6) and D11 (PA7), at 20 kHz, above hearing. Off first.
        let forward = PwmPin::new(board.PA6, OutputType::PushPull);
        let reverse = PwmPin::new(board.PA7, OutputType::PushPull);
        let mode = CountingMode::EdgeAlignedUp;
        let pwm = SimplePwm::new(board.TIM3, Some(forward), Some(reverse), None, None, khz(20), mode);
        let mut bridge = pwm.split();
        for input in [&mut bridge.ch1, &mut bridge.ch2] {
            input.set_duty_cycle_fully_off();
            input.enable();
        }

        // The encoder's two channels, on D7 (PA8) and D8 (PA9), counted by the timer itself.
        let mut settings = qei::Config::default();
        (settings.ch1_pull, settings.ch2_pull) = (Pull::Up, Pull::Up);
        let encoder = Qei::new(board.TIM1, board.PA8, board.PA9, settings);

        // The blue button pulls its pin low. USART2 goes to the ST-LINK, the USB serial port.
        let button_pin = Input::new(board.PC13, Pull::None);
        let Ok(mut serial) = UartTx::new_blocking(board.USART2, board.PA2, usart::Config::default()) else {
            return;
        };
        let Ok(mut drive) = Drive::new() else {
            return;
        };

        let mut button = Button::default();
        let mut line = Line::default();
        let mut period: u32 = 0;
        let mut watchdog = IndependentWatchdog::new(board.IWDG, WATCHDOG_TIMEOUT);
        watchdog.unleash();
        let mut every_millisecond = Ticker::every(Duration::from_millis(1));
        loop {
            every_millisecond.next().await;
            if button.pressed(button_pin.is_low()) {
                drive.press_button();
            }
            let duty = drive.step(encoder.count());
            bridge
                .ch1
                .set_duty_cycle_fraction(duty.forward.into(), FULL_DUTY.into());
            bridge
                .ch2
                .set_duty_cycle_fraction(duty.reverse.into(), FULL_DUTY.into());
            watchdog.pet();

            period = period.wrapping_add(1);
            if period.is_multiple_of(LINE_EVERY) {
                line = Line::default();
                let _ = write!(line, "{drive}\r\n");
            }
            if let Some(byte) = line.next_byte() {
                let _ = serial.blocking_write(&[byte]);
            }
        }
    }
    // --8<-- [end:firmware]
}

/// The same drive on a simulated motor: started at 0.1 s, blocked at 1 s.
#[cfg(not(target_os = "none"))]
fn main() -> Result<(), Box<dyn std::error::Error>> {
    use motor_drive::{Drive, Fault, Mode, SETPOINT, SimulatedMotor};

    let mut motor = SimulatedMotor::new()?;
    let mut drive = Drive::new()?;
    let mut speed_before = 0.0;
    for period in 1..=1_500_u32 {
        match period {
            100 => drive.press_button(),
            1_000 => {
                speed_before = motor.speed();
                motor.blocked = true;
            }
            _ => {}
        }
        let duty = drive.step(motor.count());
        motor.step(duty);
        if period.is_multiple_of(100) {
            println!("{period:>4} ms  {drive}");
        }
    }
    if (speed_before - SETPOINT).abs() > 2.0 {
        return Err(format!("the motor ran at {speed_before:.1} rad/s, expected {SETPOINT}").into());
    }
    if drive.mode() != Mode::Faulted(Fault::Stalled) {
        return Err("a blocked motor should switch the drive off".into());
    }
    Ok(())
}
