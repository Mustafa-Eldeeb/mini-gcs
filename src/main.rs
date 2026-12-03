use mavlink::dialects::common::MavMessage;
use mavlink::MavConnection;

fn main() {
    let conn = mavlink::connect::<MavMessage>("udpin:0.0.0.0:14550")
        .expect("connection failed");
    loop {
    match conn.recv() {
        Ok((_header, msg)) => match msg {
            MavMessage::HEARTBEAT(hb) => println!("HEARTBEAT: {hb:?}"),
            MavMessage::ATTITUDE(a) => println!(
                "ATTITUDE: roll={:.1}° pitch={:.1}° yaw={:.1}°",
                a.roll.to_degrees(),
                a.pitch.to_degrees(),
                a.yaw.to_degrees()
            ),
            MavMessage::GLOBAL_POSITION_INT(p) => println!(
                "POSITION: lat={:.6} lon={:.6} alt={:.1}m",
                p.lat as f64 / 1e7,
                p.lon as f64 / 1e7,
                p.alt as f64 / 1000.0
            ),
            _ => {}
        },
        Err(e) => eprintln!("recv error: {e:?}"),
    }
}
}