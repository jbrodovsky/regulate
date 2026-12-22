//! Control allocation: four elevons, two axes, and a demand that grows past what they can do.
//!
//! A flying wing holds a pitch command while the roll command grows. The three allocators agree
//! until the first elevon saturates. After that they differ in how much of the demand they still
//! meet, and in which axis they give up first.
//!
//! Run it with `cargo run -p regulate-examples --example allocation`.

use std::error::Error;

use nalgebra::{Matrix2x4, Vector2, Vector4};
use regulate::allocation::{WlsConfig, pseudo_inverse, redistributed_pseudo_inverse, weighted_least_squares};
use regulate::{ControlError, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, check};

/// The pitch acceleration demanded throughout, in rad/s².
const PITCH_DEMAND: f64 = 3.0;

/// The roll and pitch each allocator achieves for one roll demand.
#[derive(Debug, Clone, Copy)]
struct Achieved {
    /// The roll acceleration demanded, in rad/s².
    demand: f64,
    /// $B u$ from the pseudo-inverse, clamped to the limits afterwards.
    clamped: Vector2<f64>,
    /// $B u$ from the redistributed pseudo-inverse.
    redistributed: Vector2<f64>,
    /// $B u$ from weighted least squares.
    weighted: Vector2<f64>,
}

/// Allocates one demand with all three allocators.
fn allocate(roll_demand: f64) -> Result<Achieved, ControlError> {
    // --8<-- [start:allocate]
    // Rows: roll and pitch acceleration. Columns: elevons from the left tip to the right tip.
    let effectiveness = Matrix2x4::new(
        3.0, 1.0, -1.0, -3.0, //
        1.0, 2.0, 2.0, 1.0,
    );
    let limits = [OutputLimits::symmetric(1.0)?; 4];
    let demand = Vector2::new(roll_demand, PITCH_DEMAND);

    let unlimited = pseudo_inverse(&effectiveness, &demand)?;
    let redistributed = redistributed_pseudo_inverse(&effectiveness, &demand, &limits)?;
    let config = WlsConfig {
        virtual_weights: Vector2::new(1.0, 10.0), // pitch matters more than roll
        actuator_weights: Vector4::repeat(1.0),
        preferred: Vector4::zeros(),
        priority: 1e3,
    };
    let weighted = weighted_least_squares(&config, &effectiveness, &demand, &limits)?;
    // --8<-- [end:allocate]
    Ok(Achieved {
        demand: roll_demand,
        // The pseudo-inverse knows no limits, but the elevons do.
        clamped: effectiveness * unlimited.map(|deflection| deflection.clamp(-1.0, 1.0)),
        redistributed: effectiveness * redistributed,
        weighted: effectiveness * weighted,
    })
}

/// Picks the allocator's result out of a run.
type Pick = fn(&Achieved) -> Vector2<f64>;

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let sweep = (0..=180_u32)
        .map(|tick| allocate(f64::from(tick) * 0.05))
        .collect::<Result<Vec<_>, _>>()?;

    println!("achieved (roll, pitch) in rad/s^2, for a pitch demand of {PITCH_DEMAND}");
    println!(
        "{:>6} {:>18} {:>18} {:>18}",
        "roll", "clamped", "redistributed", "weighted"
    );
    for row in sweep.iter().step_by(20) {
        println!(
            "{:>6.1} {:>9.2}, {:>7.2} {:>9.2}, {:>7.2} {:>9.2}, {:>7.2}",
            row.demand,
            row.clamped.x,
            row.clamped.y,
            row.redistributed.x,
            row.redistributed.y,
            row.weighted.x,
            row.weighted.y
        );
    }

    let roll = |pick: Pick| {
        sweep
            .iter()
            .map(move |row| (row.demand, pick(row).x))
            .collect::<Vec<_>>()
    };
    let pitch = |pick: Pick| {
        sweep
            .iter()
            .map(move |row| (row.demand, pick(row).y))
            .collect::<Vec<_>>()
    };
    options.save(
        "allocation",
        &Figure::new("roll demand (rad/s²)", "achieved roll (rad/s²)")
            .line("demand", Color::Black, [(0.0, 0.0), (9.0, 9.0)])
            .line("pseudo-inverse, clamped", Color::Orange, roll(|row| row.clamped))
            .line("redistributed", Color::Green, roll(|row| row.redistributed))
            .line("weighted least squares", Color::Blue, roll(|row| row.weighted))
            .legend(Corner::LowerRight)
            .panel("achieved pitch (rad/s²)")
            .line("", Color::Black, [(0.0, PITCH_DEMAND), (9.0, PITCH_DEMAND)])
            .line("", Color::Orange, pitch(|row| row.clamped))
            .line("", Color::Green, pitch(|row| row.redistributed))
            .line("", Color::Blue, pitch(|row| row.weighted))
            .y_range(0.0..4.0),
    )?;

    for row in &sweep {
        // Up to 6.5 rad/s² of roll the demand is attainable: the tips saturate, the inner pair is left.
        if row.demand < 6.45 {
            check(
                (row.weighted - Vector2::new(row.demand, PITCH_DEMAND)).norm() < 1e-3,
                "weighted least squares should meet every attainable demand",
            )?;
        }
        check((row.weighted.y - PITCH_DEMAND).abs() < 0.05, "pitch should be kept")?;
    }
    Ok(())
}
