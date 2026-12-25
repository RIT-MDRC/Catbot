use rclrs::*;
use ros_env::catbot_interfaces::{
    msg::{PolicyAction, PolicyActionAck},
    srv::{RunScript, RunScript_Request, RunScript_Response},
};
use std::time::{Duration, Instant};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("rust_probe")?;
    let ack =
        node.create_publisher::<PolicyActionAck>("/rust_probe/ack".keep_last(1).reliable())?;
    let _input = node.create_subscription(
        "/rust_probe/action".keep_last(1).reliable(),
        move |m: PolicyAction| {
            let valid = m.command.positions_degrees == vec![m.sequence as f64; 12]
                && m.command.actuator_names.len() == 12;
            ack.publish(PolicyActionAck {
                session: m.session,
                sequence: m.sequence,
                forwarded: valid,
            })
            .expect("ack");
            println!("ack {}", m.sequence);
        },
    )?;
    let status = node.create_publisher::<PolicyActionAck>(
        "/rust_probe/status"
            .keep_last(1)
            .reliable()
            .transient_local(),
    )?;
    let level = node
        .declare_parameter("level")
        .default(0_i64)
        .validate(|v| {
            if (0..=2).contains(v) {
                Ok(())
            } else {
                Err("level outside 0..2".into())
            }
        })
        .mandatory()?;
    level.on_change(move |v| {
        status
            .publish(PolicyActionAck {
                sequence: *v as u64,
                ..Default::default()
            })
            .expect("status")
    });
    let _server =
        node.create_service::<RunScript, _>("/rust_probe/echo", |req: RunScript_Request| {
            RunScript_Response {
                success: true,
                message: req.name,
            }
        })?;
    let client = node.create_client::<RunScript>("/rust_probe/peer")?;
    let ticks =
        node.create_publisher::<PolicyAction>("/rust_probe/tick".keep_last(1).best_effort())?;
    let start = Instant::now();
    let commands = executor.commands().clone();
    let mut count = 0_u64;
    let _timer = node.create_timer_repeating(Duration::from_millis(20), move || {
        if level.get() == 2 {
            commands.halt_spinning();
            return;
        }
        count += 1;
        ticks
            .publish(PolicyAction {
                sequence: start.elapsed().as_nanos() as u64,
                session: count.to_string(),
                ..Default::default()
            })
            .expect("tick");
        println!("tick {count}");
        if count % 10 == 0 {
            let name = count.to_string();
            drop(
                client
                    .call_then(
                        RunScript_Request { name: name.clone() },
                        move |r: RunScript_Response| {
                            assert!(r.success && r.message == name);
                            println!("verified {name}");
                        },
                    )
                    .expect("peer"),
            );
        }
    })?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
