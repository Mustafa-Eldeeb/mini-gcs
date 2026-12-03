use mavlink::dialects::common::MavMessage;
use mavlink::MavConnection;

fn main() {
    let conn = mavlink::connect::<MavMessage>("udpin:0.0.0.0:14550")
        .expect("connection failed");
    loop {
        match conn.recv() {
            Ok((_header, msg)) => println!("{msg:?}"),
            Err(e) => eprintln!("recv error: {e:?}"),
        }
    }
}