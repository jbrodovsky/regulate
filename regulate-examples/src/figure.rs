//! SVG figures for the user guide, drawn in Rust with `plotters`.
//!
//! An example builds a [`Figure`] from its responses and saves it when run with `--figure`. The
//! SVG lands in `docs/examples/figures/<name>.svg`, where the guide embeds it. Output is
//! deterministic: the same data gives the same bytes.
//!
//! A figure is one or more panels stacked over a shared x axis, such as the output over the
//! command that produced it.
//!
//! # Examples
//!
//! ```no_run
//! use regulate_examples::figure::{Color, Figure};
//!
//! let path = Figure::new("time (s)", "speed (rad/s)")
//!     .line("setpoint", Color::Black, [(0.0, 50.0), (1.0, 50.0)])
//!     .line("speed", Color::Blue, [(0.0, 0.0), (1.0, 50.0)])
//!     .panel("voltage (V)")
//!     .line("command", Color::Blue, [(0.0, 5.0), (1.0, 1.05)])
//!     .limit("supply", 12.0)
//!     .save("speed")?;
//! assert!(path.ends_with("speed.svg"));
//! # Ok::<(), std::io::Error>(())
//! ```

use std::fmt;
use std::fs;
use std::io;
use std::ops::Range;
use std::path::{Path, PathBuf};

use num_traits::ToPrimitive;

use plotters::coord::Shift;
use plotters::prelude::{
    ChartBuilder, Circle, DrawingArea, IntoDrawingArea, LineSeries, PathElement, RGBColor, SVGBackend,
    SeriesLabelPosition, WHITE,
};
use plotters::style::{Color as _, ShapeStyle};

/// Figure width in pixels.
const WIDTH: u32 = 800;
/// Height of a figure's first panel in pixels, and of a figure with only one.
const FIRST_PANEL_HEIGHT: u32 = 320;
/// Height of every further panel in pixels.
const PANEL_HEIGHT: u32 = 210;
/// Margin around each panel in pixels.
const MARGIN: u32 = 10;
/// Height of the x axis' labels in pixels.
const X_LABELS: u32 = 38;
/// Width of the y axis' labels in pixels.
const Y_LABELS: u32 = 62;
/// Fraction of the data range added above and below so lines don't touch the frame.
const VERTICAL_PADDING: f64 = 0.06;

/// A color from the figure palette.
///
/// A small fixed set, so every example's figures read the same way: black for the setpoint, blue
/// for the response, grey for raw measurements, red for limits.
///
/// # Examples
///
/// ```
/// use regulate_examples::figure::Color;
///
/// assert_ne!(Color::Blue, Color::Grey);
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Color {
    /// The setpoint or reference.
    Black,
    /// The response.
    Blue,
    /// Raw measurements.
    Grey,
    /// A second response, for comparison.
    Orange,
    /// A third response, for comparison.
    Green,
    /// Bounds and limits.
    Red,
}

/// Where a panel's legend goes: a corner of the plot area.
///
/// # Examples
///
/// ```
/// use regulate_examples::figure::Corner;
///
/// assert_eq!(Corner::default(), Corner::UpperLeft);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Corner {
    /// Top left, unless a panel asks for another.
    #[default]
    UpperLeft,
    /// Top right.
    UpperRight,
    /// Bottom left.
    LowerLeft,
    /// Bottom right.
    LowerRight,
}

impl Corner {
    /// The corner as `plotters` names it.
    const fn position(self) -> SeriesLabelPosition {
        match self {
            Self::UpperLeft => SeriesLabelPosition::UpperLeft,
            Self::UpperRight => SeriesLabelPosition::UpperRight,
            Self::LowerLeft => SeriesLabelPosition::LowerLeft,
            Self::LowerRight => SeriesLabelPosition::LowerRight,
        }
    }
}

impl Color {
    /// The color as RGB.
    const fn rgb(self) -> RGBColor {
        match self {
            Self::Black => RGBColor(0x20, 0x21, 0x24),
            Self::Blue => RGBColor(0x1a, 0x73, 0xe8),
            Self::Grey => RGBColor(0x9a, 0xa0, 0xa6),
            Self::Orange => RGBColor(0xe8, 0x71, 0x0a),
            Self::Green => RGBColor(0x18, 0x80, 0x38),
            Self::Red => RGBColor(0xd9, 0x30, 0x25),
        }
    }
}

/// How a series is drawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mark {
    /// A solid line through the points.
    Line,
    /// Unconnected dots.
    Dots,
    /// A thin horizontal line across the panel; its points are ignored for the x range.
    Level,
}

/// One thing drawn on a panel.
#[derive(Clone, Debug)]
struct Series {
    /// How it is drawn.
    mark: Mark,
    /// Legend text; empty for no legend entry.
    label: String,
    /// Its color.
    color: Color,
    /// The points.
    points: Vec<(f64, f64)>,
}

/// One set of axes.
#[derive(Clone, Debug)]
struct Panel {
    /// The y axis label.
    y_label: String,
    /// What to draw, in drawing order.
    series: Vec<Series>,
    /// Where the legend goes.
    legend: Corner,
    /// The y range, if the example fixes it.
    y_range: Option<Range<f64>>,
}

impl Panel {
    /// An empty panel.
    fn new(y_label: &str) -> Self {
        Self {
            y_label: y_label.to_owned(),
            series: Vec::new(),
            legend: Corner::default(),
            y_range: None,
        }
    }

    /// The y range: the fixed one, or one that covers every finite point, with padding.
    fn vertical_range(&self) -> Option<Range<f64>> {
        if let Some(range) = &self.y_range {
            return Some(range.clone());
        }
        let (low, high) = finite_extent(self.points().map(|(_, y)| y))?;
        // A flat series still gets a visible range.
        let padding = if high > low {
            VERTICAL_PADDING * (high - low)
        } else {
            1.0
        };
        Some((low - padding)..(high + padding))
    }

    /// Every point of every series.
    fn points(&self) -> impl Iterator<Item = (f64, f64)> {
        self.series.iter().flat_map(|series| series.points.iter().copied())
    }
}

/// A chart for the user guide: panels of lines, dots and limits, stacked over a shared x axis.
///
/// Series go to the last panel added, and are drawn in the order they are added.
///
/// # Examples
///
/// ```
/// use regulate_examples::figure::{Color, Figure};
///
/// let figure = Figure::new("time (s)", "position (m)")
///     .line("position", Color::Blue, [(0.0, 0.0), (1.0, 1.0)])
///     .panel("force (N)")
///     .line("force", Color::Blue, [(0.0, 4.0), (1.0, 0.0)]);
/// assert!(format!("{figure:?}").contains("force (N)"));
/// ```
#[derive(Clone, Debug)]
pub struct Figure {
    /// The x axis label.
    x_label: String,
    /// The panels above the current one.
    finished: Vec<Panel>,
    /// The panel that series are added to.
    current: Panel,
    /// Whether one unit is as long on both axes, for a path in the plane.
    equal_axes: bool,
}

impl Figure {
    /// Starts a figure with one empty panel.
    ///
    /// # Arguments
    ///
    /// * `x_label` - The x axis label, such as `"time (s)"`.
    /// * `y_label` - The first panel's y axis label, such as `"position (m)"`.
    ///
    /// # Returns
    ///
    /// A figure with nothing on it yet.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::figure::Figure;
    ///
    /// let figure = Figure::new("time (s)", "position (m)");
    /// assert!(format!("{figure:?}").contains("position (m)"));
    /// ```
    pub fn new(x_label: &str, y_label: &str) -> Self {
        Self {
            x_label: x_label.to_owned(),
            finished: Vec::new(),
            current: Panel::new(y_label),
            equal_axes: false,
        }
    }

    /// Starts another panel below the last one.
    ///
    /// # Arguments
    ///
    /// * `y_label` - The new panel's y axis label.
    ///
    /// # Returns
    ///
    /// The figure, for chaining.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::figure::{Color, Corner, Figure};
    ///
    /// let figure = Figure::new("time (s)", "position (m)")
    ///     .line("position", Color::Blue, [(0.0, 0.0), (1.0, 1.0)])
    ///     .panel("force (N)")
    ///     .legend(Corner::UpperRight);
    /// assert!(format!("{figure:?}").contains("force (N)"));
    /// ```
    #[must_use]
    pub fn panel(mut self, y_label: &str) -> Self {
        self.finished
            .push(std::mem::replace(&mut self.current, Panel::new(y_label)));
        self
    }

    /// Moves the current panel's legend to another corner, out of the way of the data.
    ///
    /// # Arguments
    ///
    /// * `corner` - Where the legend goes; [`Corner::UpperLeft`] if this is never called.
    ///
    /// # Returns
    ///
    /// The figure, for chaining.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::figure::{Color, Corner, Figure};
    ///
    /// let figure = Figure::new("time (s)", "position (m)")
    ///     .line("position", Color::Blue, [(0.0, 0.0), (1.0, 1.0)])
    ///     .legend(Corner::LowerRight);
    /// assert!(format!("{figure:?}").contains("legend: LowerRight"));
    /// ```
    #[must_use]
    pub const fn legend(mut self, corner: Corner) -> Self {
        self.current.legend = corner;
        self
    }

    /// Fixes the current panel's y range, for a response that runs away.
    ///
    /// A line is cut where it leaves the range.
    ///
    /// # Arguments
    ///
    /// * `range` - The range to show.
    ///
    /// # Returns
    ///
    /// The figure, for chaining.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::figure::{Color, Corner, Figure};
    ///
    /// let figure = Figure::new("time (s)", "angle (rad)")
    ///     .line("falling", Color::Red, [(0.0, 0.1), (1.0, 40.0)])
    ///     .legend(Corner::UpperLeft)
    ///     .y_range(-1.0..1.0);
    /// assert!(format!("{figure:?}").contains("Some(-1.0..1.0)"));
    /// ```
    #[must_use]
    pub const fn y_range(mut self, range: Range<f64>) -> Self {
        self.current.y_range = Some(range);
        self
    }

    /// Draws one unit as long on both axes, for a path in the plane.
    ///
    /// # Returns
    ///
    /// The figure, for chaining.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::figure::{Color, Figure};
    ///
    /// let figure = Figure::new("x (m)", "y (m)")
    ///     .line("path", Color::Blue, [(0.0, 0.0), (1.0, 1.0)])
    ///     .equal_axes();
    /// assert!(format!("{figure:?}").contains("equal_axes: true"));
    /// ```
    #[must_use]
    pub const fn equal_axes(mut self) -> Self {
        self.equal_axes = true;
        self
    }

    /// Adds a solid line to the current panel.
    ///
    /// # Arguments
    ///
    /// * `label` - Legend text; empty for no legend entry.
    /// * `color` - Its color.
    /// * `points` - `(x, y)` points, in x order.
    ///
    /// # Returns
    ///
    /// The figure, for chaining.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::figure::{Color, Corner, Figure};
    ///
    /// let figure = Figure::new("time (s)", "position (m)")
    ///     .line("position", Color::Blue, [(0.0, 0.0), (1.0, 1.0)])
    ///     .legend(Corner::LowerRight);
    /// assert!(format!("{figure:?}").contains("mark: Line"));
    /// ```
    #[must_use]
    pub fn line(self, label: &str, color: Color, points: impl IntoIterator<Item = (f64, f64)>) -> Self {
        self.series(Mark::Line, label, color, points.into_iter().collect())
    }

    /// Adds unconnected dots to the current panel, for raw measurements.
    ///
    /// # Arguments
    ///
    /// * `label` - Legend text; empty for no legend entry.
    /// * `color` - Its color.
    /// * `points` - `(x, y)` points.
    ///
    /// # Returns
    ///
    /// The figure, for chaining.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::figure::{Color, Corner, Figure};
    ///
    /// let figure = Figure::new("time (s)", "position (m)")
    ///     .dots("position", Color::Blue, [(0.0, 0.0), (1.0, 1.0)])
    ///     .legend(Corner::LowerRight);
    /// assert!(format!("{figure:?}").contains("mark: Dots"));
    /// ```
    #[must_use]
    pub fn dots(self, label: &str, color: Color, points: impl IntoIterator<Item = (f64, f64)>) -> Self {
        self.series(Mark::Dots, label, color, points.into_iter().collect())
    }

    /// Adds a red horizontal line to the current panel, for an actuator limit.
    ///
    /// # Arguments
    ///
    /// * `label` - Legend text; empty for no legend entry.
    /// * `level` - The limit.
    ///
    /// # Returns
    ///
    /// The figure, for chaining.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::figure::{Color, Corner, Figure};
    ///
    /// let figure = Figure::new("time (s)", "voltage (V)")
    ///     .line("command", Color::Blue, [(0.0, 12.0), (1.0, 1.0)])
    ///     .legend(Corner::UpperRight)
    ///     .limit("supply", 12.0);
    /// assert!(format!("{figure:?}").contains("supply"));
    /// ```
    #[must_use]
    pub fn limit(self, label: &str, level: f64) -> Self {
        self.series(Mark::Level, label, Color::Red, vec![(f64::NAN, level)])
    }

    /// Adds a series to the current panel.
    fn series(mut self, mark: Mark, label: &str, color: Color, points: Vec<(f64, f64)>) -> Self {
        self.current.series.push(Series {
            mark,
            label: label.to_owned(),
            color,
            points,
        });
        self
    }

    /// Draws the figure to `docs/examples/figures/<name>.svg`.
    ///
    /// # Arguments
    ///
    /// * `name` - The file name, without `.svg`.
    ///
    /// # Returns
    ///
    /// The path written.
    ///
    /// # Errors
    ///
    /// Any I/O error creating the directory or file, or a drawing error, as an `io::Error`. A
    /// panel with no finite points is an `InvalidInput` error.
    ///
    /// # Examples
    ///
    /// ```no_run
    /// use regulate_examples::figure::{Color, Figure};
    ///
    /// let path = Figure::new("time (s)", "speed").line("speed", Color::Blue, [(0.0, 0.0), (1.0, 0.5)]).save("speed")?;
    /// assert!(path.ends_with("speed.svg"));
    /// # Ok::<(), std::io::Error>(())
    /// ```
    pub fn save(&self, name: &str) -> io::Result<PathBuf> {
        let directory = figures_directory();
        fs::create_dir_all(&directory)?;
        let path = directory.join(format!("{name}.svg"));
        self.draw(&path)?;
        Ok(path)
    }

    /// The panels, top to bottom.
    fn panels(&self) -> impl Iterator<Item = &Panel> {
        self.finished.iter().chain(std::iter::once(&self.current))
    }

    /// The x range covering every panel.
    fn horizontal_range(&self) -> Option<Range<f64>> {
        let (low, high) = finite_extent(self.panels().flat_map(Panel::points).map(|(x, _)| x))?;
        let padding = if self.equal_axes {
            VERTICAL_PADDING * (high - low)
        } else {
            0.0
        };
        Some((low - padding)..if high > low { high + padding } else { low + 1.0 })
    }

    /// The height of a panel in pixels.
    fn panel_height(&self, index: usize, x_range: &Range<f64>, y_range: &Range<f64>) -> u32 {
        if self.equal_axes {
            let frame_width = Y_LABELS.saturating_add(MARGIN.saturating_mul(2));
            let frame_height = X_LABELS.saturating_add(MARGIN.saturating_mul(2));
            let scale = f64::from(WIDTH.saturating_sub(frame_width)) / (x_range.end - x_range.start);
            let plot_height = (scale * (y_range.end - y_range.start)).round().to_u32();
            return plot_height.unwrap_or(FIRST_PANEL_HEIGHT).saturating_add(frame_height);
        }
        if index == 0 { FIRST_PANEL_HEIGHT } else { PANEL_HEIGHT }
    }

    /// Draws the figure to an SVG file at `path`.
    fn draw(&self, path: &Path) -> io::Result<()> {
        let empty = || io::Error::new(io::ErrorKind::InvalidInput, "a panel has no finite points to draw");
        let x_range = self.horizontal_range().ok_or_else(empty)?;
        let mut layout = Vec::new();
        let mut height = 0_u32;
        for (index, panel) in self.panels().enumerate() {
            let y_range = panel.vertical_range().ok_or_else(empty)?;
            let panel_height = self.panel_height(index, &x_range, &y_range);
            height = height.saturating_add(panel_height);
            layout.push((panel, y_range, panel_height));
        }
        let root = SVGBackend::new(path, (WIDTH, height)).into_drawing_area();
        root.fill(&WHITE).map_err(drawing)?;
        let mut remaining = root.clone();
        for (panel, y_range, panel_height) in layout {
            let (area, below) = remaining.split_vertically(panel_height);
            self.draw_panel(&area, panel, &x_range, &y_range)?;
            remaining = below;
        }
        root.present().map_err(drawing)
    }

    /// Draws one panel on its part of the figure.
    fn draw_panel(
        &self,
        area: &DrawingArea<SVGBackend<'_>, Shift>,
        panel: &Panel,
        x_range: &Range<f64>,
        y_range: &Range<f64>,
    ) -> io::Result<()> {
        let mut chart = ChartBuilder::on(area)
            .margin(MARGIN)
            .x_label_area_size(X_LABELS)
            .y_label_area_size(Y_LABELS)
            .build_cartesian_2d(x_range.clone(), y_range.clone())
            .map_err(drawing)?;
        chart
            .configure_mesh()
            .disable_mesh()
            .x_desc(self.x_label.as_str())
            .y_desc(panel.y_label.as_str())
            .y_labels(if self.equal_axes { 10 } else { 6 })
            .x_label_formatter(&|value: &f64| tick(*value))
            .y_label_formatter(&|value: &f64| tick(*value))
            .draw()
            .map_err(drawing)?;
        for series in &panel.series {
            let color = series.color.rgb();
            let labelled = !series.label.is_empty();
            match series.mark {
                Mark::Dots => {
                    let style = ShapeStyle::from(color).filled();
                    let dots = visible(&series.points, y_range).concat();
                    let drawn = chart
                        .draw_series(dots.into_iter().map(|point| Circle::new(point, 2, style)))
                        .map_err(drawing)?;
                    if labelled {
                        drawn
                            .label(series.label.as_str())
                            .legend(move |(x, y)| Circle::new((x.saturating_add(10), y), 2, style));
                    }
                }
                Mark::Line | Mark::Level => {
                    let (width, runs) = if series.mark == Mark::Level {
                        let across = |&(_, level): &(f64, f64)| vec![(x_range.start, level), (x_range.end, level)];
                        (1, series.points.iter().map(across).collect())
                    } else {
                        (2, visible(&thin(&series.points, x_range, y_range), y_range))
                    };
                    let style = ShapeStyle::from(color).stroke_width(width);
                    for (index, run) in runs.into_iter().enumerate() {
                        let drawn = chart.draw_series(LineSeries::new(run, style)).map_err(drawing)?;
                        if labelled && index == 0 {
                            drawn
                                .label(series.label.as_str())
                                .legend(move |(x, y)| PathElement::new(vec![(x, y), (x.saturating_add(20), y)], style));
                        }
                    }
                }
            }
        }
        if panel.series.iter().any(|series| !series.label.is_empty()) {
            chart
                .configure_series_labels()
                .position(panel.legend.position())
                .background_style(WHITE.mix(0.8))
                .draw()
                .map_err(drawing)?;
        }
        Ok(())
    }
}

/// Drops points that would land within a pixel of the last one kept, so a long run stays small.
fn thin(points: &[(f64, f64)], x_range: &Range<f64>, y_range: &Range<f64>) -> Vec<(f64, f64)> {
    let pixel_width = (x_range.end - x_range.start) / f64::from(WIDTH);
    let pixel_height = (y_range.end - y_range.start) / f64::from(FIRST_PANEL_HEIGHT);
    let mut kept: Vec<(f64, f64)> = Vec::new();
    let mut skipped = None;
    for &(x, y) in points {
        let near = kept
            .last()
            .is_some_and(|&(last_x, last_y)| (x - last_x).abs() < pixel_width && (y - last_y).abs() < pixel_height);
        if near {
            skipped = Some((x, y));
        } else {
            kept.push((x, y));
            skipped = None;
        }
    }
    kept.extend(skipped);
    kept
}

/// Splits points into runs that stay inside the y range.
fn visible(points: &[(f64, f64)], y_range: &Range<f64>) -> Vec<Vec<(f64, f64)>> {
    points
        .split(|(x, y)| !(x.is_finite() && *y >= y_range.start && *y <= y_range.end))
        .filter(|run| !run.is_empty())
        .map(<[_]>::to_vec)
        .collect()
}

/// A tick label without trailing zeros. Adding zero turns $-0$ into $0$.
fn tick(value: f64) -> String {
    format!("{}", (value * 1e6).round() / 1e6 + 0.0)
}

/// The smallest and largest finite values, or `None` if there are none.
fn finite_extent(values: impl Iterator<Item = f64>) -> Option<(f64, f64)> {
    values
        .filter(|value| value.is_finite())
        .fold(None, |extent, value| match extent {
            None => Some((value, value)),
            Some((low, high)) => Some((low.min(value), high.max(value))),
        })
}

/// Wraps a `plotters` drawing error as an `io::Error`.
fn drawing<E: fmt::Display>(error: E) -> io::Error {
    io::Error::other(error.to_string())
}

/// `docs/examples/figures` in the workspace.
fn figures_directory() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("docs")
        .join("examples")
        .join("figures")
}

#[cfg(test)]
mod tests {
    use super::{Color, Figure, finite_extent, thin, visible};

    #[test]
    fn extent_skips_non_finite_values() {
        assert_eq!(
            finite_extent([f64::NAN, 2.0, -1.0, f64::INFINITY].into_iter()),
            Some((-1.0, 2.0))
        );
        assert_eq!(finite_extent([f64::NAN].into_iter()), None);
    }

    #[test]
    fn limits_count_for_the_y_range_only() {
        let figure = Figure::new("x", "y")
            .line("line", Color::Black, [(0.0, 0.0), (2.0, 1.0)])
            .limit("limit", 4.0);
        assert_eq!(figure.horizontal_range().unwrap(), 0.0..2.0);
        assert!(figure.current.vertical_range().unwrap().contains(&4.0));
    }

    #[test]
    fn thinning_keeps_jumps_and_the_last_point() {
        let points: Vec<_> = (0..=10_000)
            .map(|step| (f64::from(step), if step == 5_000 { 1.0 } else { 0.0 }))
            .collect();
        let kept = thin(&points, &(0.0..10_000.0), &(0.0..1.0));
        assert!(kept.len() < 1_000);
        assert!(kept.contains(&(5_000.0, 1.0)));
        assert_eq!(kept.last(), Some(&(10_000.0, 0.0)));
    }

    #[test]
    fn a_line_is_cut_where_it_leaves_the_range() {
        let runs = visible(&[(0.0, 0.0), (1.0, 5.0), (2.0, 0.5)], &(0.0..1.0));
        assert_eq!(runs, [vec![(0.0, 0.0)], vec![(2.0, 0.5)]]);
    }

    #[test]
    fn an_empty_panel_is_an_error() {
        let path = std::env::temp_dir().join("regulate-figure-test-empty.svg");
        assert!(Figure::new("x", "y").draw(&path).is_err());
    }

    #[test]
    fn draws_deterministic_svg() {
        let figure = Figure::new("time", "position")
            .dots("measurement", Color::Grey, [(0.0, 0.2), (1.0, 0.7)])
            .line("setpoint", Color::Black, [(0.0, 0.0), (1.0, 0.5)])
            .panel("force")
            .line("command", Color::Blue, [(0.0, 1.0), (1.0, 0.0)])
            .limit("", 2.0);
        let first = std::env::temp_dir().join("regulate-figure-test-first.svg");
        let second = std::env::temp_dir().join("regulate-figure-test-second.svg");
        figure.draw(&first).unwrap();
        figure.draw(&second).unwrap();
        let contents = std::fs::read_to_string(&first).unwrap();
        assert!(contents.starts_with("<svg"));
        assert!(contents.contains("setpoint") && contents.contains("force"));
        assert_eq!(contents, std::fs::read_to_string(&second).unwrap());
    }
}
