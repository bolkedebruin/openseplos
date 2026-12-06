//! The BLE module on USART3 (hardware only; the AT sequence is in
//! `comms::ble`).

use embassy_stm32::gpio::{Level, Output};
use embassy_stm32::usart::BufferedUart;
use embassy_time::Duration;
use embedded_io_async::{Read, ReadReady, Write};

use crate::comms::ble::{command, Action, Ble, LineReader};
use crate::comms::modbus::handler::{Port, SharedState};
use crate::comms::modbus::task;

/// BLE module on USART3, as C 0x08009AC4 / 0x080093AC (`crate::comms::ble`):
/// the reset pulse, the key press and the AT configuration, then a Modbus slave at the
/// pack address with the same handler as the RS485 ports, reads only.
#[embassy_executor::task]
pub async fn ble_task(
    mut uart: BufferedUart<'static>,
    mut reset: Output<'static>,
    mut key: Output<'static>,
    state: &'static SharedState,
) {
    // Serial number from the calibration page (after its version prefix), MCU unique ID words
    // (C copies 0x1FFFF7E8 / 0x1FFFF7EC to 0x2000094C, 0x0800CDA8).
    let uid = [embassy_stm32::pac::UID.uid(0).read(), embassy_stm32::pac::UID.uid(1).read()];
    let secondary = state.secondary.get();
    let serial = crate::comms::can::victron::SERIAL_OFFSET; // after the version prefix
    let mut ble = Ble::new(&secondary[serial..serial + 0x1E], uid);
    configure(&mut uart, &mut reset, &mut key, &mut ble).await;
    serve_modbus(&mut uart, state).await
}

/// The AT configuration, one [`Ble::tick`] a millisecond with the module's
/// line (`LineReader`, after a command was sent), until the port is a
/// Modbus slave.
async fn configure(uart: &mut BufferedUart<'static>, reset: &mut Output<'static>, key: &mut Output<'static>, ble: &mut Ble) {
    let mut reader = LineReader::new();
    let mut ticker = embassy_time::Ticker::every(Duration::from_millis(1));
    while !ble.in_modbus() {
        ticker.next().await;
        while uart.read_ready().unwrap_or(false) {
            let mut b = [0u8; 1];
            if uart.read(&mut b).await.is_err() {
                break;
            }
            reader.push(b[0]);
        }
        let line = reader.line();
        let act = ble.tick(line);
        if line.is_some() {
            reader.clear();
        }
        match act {
            Action::Reset(held) => reset.set_level(if held { Level::High } else { Level::Low }),
            Action::PressKey(pressed) => key.set_level(if pressed { Level::Low } else { Level::High }),
            Action::Send(n) => {
                reader.clear();
                let _ = uart.write_all(command(n, &ble.name)).await;
            }
            Action::Modbus => defmt::info!("BLE configured, Modbus on USART3"),
            Action::None => {}
        }
    }
}

/// Modbus at the pack address (rt+0x70) over BLE, with the RS485 ports'
/// handler, reads only (`handler::refuse_on_port`: the module has no PIN).
async fn serve_modbus(uart: &mut BufferedUart<'static>, state: &'static SharedState) -> ! {
    let mut rx = [0u8; 256];
    let mut tx = [0u8; 256];
    loop {
        let n = read_frame(uart, &mut rx).await;
        if n < 4 {
            continue;
        }
        let addr = task::pack_address(state);
        if let Ok((tx_len, action)) = task::serve_frame(state, &rx[..n], addr, Port::Ble, &mut tx).await {
            let action = task::before_reply(action, state);
            if tx_len > 0 {
                let _ = uart.write_all(&tx[..tx_len]).await;
                let _ = uart.flush().await;
            }
            task::execute_write_action(action, state);
        }
    }
}

/// A frame: the bytes until 3 ms pass without one (0 after a read error).
async fn read_frame(uart: &mut BufferedUart<'static>, rx: &mut [u8; 256]) -> usize {
    let mut n = match uart.read(rx).await {
        Ok(n) => n,
        Err(_) => return 0,
    };
    while n < rx.len() {
        match embassy_time::with_timeout(Duration::from_millis(3), uart.read(&mut rx[n..])).await {
            Ok(Ok(k)) => n += k,
            _ => break,
        }
    }
    n
}
