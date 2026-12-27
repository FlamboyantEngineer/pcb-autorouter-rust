//! Length for a line: rows of equal teeth on its straight parts, and small bumps.

use std::f64::consts::SQRT_2;

use super::{Point, distance_between};

/// Whether a shape has room, given the line, the part of it that the shape takes the place of, and the shape.
pub(super) type Clear<'a> = dyn Fn(&[Point], [Point; 2], &[Point]) -> bool + 'a;

/// What four corners of a tooth cut off, in chamfers.
const CORNERS: f64 = 4.0 * (2.0 - SQRT_2);
/// What a bump gains, in heights.
pub(super) const BUMP: f64 = 2.0 * (SQRT_2 - 1.0);
/// Heights of teeth that are tried, from just enough to the highest.
const LEVELS: i32 = 8;
/// Straight parts of a line where a row is tried, the longest first.
const MAX_PARTS: usize = 24;

/// The sizes of teeth, in nanometres.
#[derive(Clone, Copy)]
pub(super) struct Teeth {
    /// Between the middles of two legs beside each other.
    pub pitch: f64,
    /// The highest tooth.
    pub most: f64,
}

impl Teeth {
    fn chamfer(self) -> f64 {
        0.3 * self.pitch
    }

    fn gain(self, height: f64) -> f64 {
        2.0 * height - CORNERS * self.chamfer()
    }

    fn height(self, gain: f64) -> f64 {
        f64::midpoint(gain, CORNERS * self.chamfer())
    }

    fn least(self) -> f64 {
        3.0 * self.chamfer()
    }
}

/// A straight part of a line, with places in nanometres along it.
#[derive(Clone, Copy)]
struct Part {
    from: Point,
    along: [f64; 2],
    length: f64,
}

impl Part {
    fn new(from: Point, to: Point) -> Self {
        let length = distance_between(from, to);
        let along = [0, 1].map(|axis| (to[axis] - from[axis]) as f64 / length.max(1.0));
        Self {
            from,
            along,
            length,
        }
    }

    /// `side` is 1 or -1: to the left or to the right of the line, with Y up.
    fn at(self, along: f64, side: f64, height: f64) -> Point {
        let [x, y] = self.along;
        let normal = [-y * side, x * side];
        [0, 1].map(|axis| {
            let offset = self.along[axis] * along + normal[axis] * height;
            self.from[axis] + offset.round() as i64
        })
    }

    fn tooth(self, teeth: Teeth, start: f64, side: f64, height: f64) -> Vec<Point> {
        let (cut, pitch) = (teeth.chamfer(), teeth.pitch);
        [
            (start - cut, 0.0),
            (start, cut),
            (start, height - cut),
            (start + cut, height),
            (start + pitch - cut, height),
            (start + pitch, height - cut),
            (start + pitch, cut),
            (start + pitch + cut, 0.0),
        ]
        .map(|(along, height)| self.at(along, side, height))
        .to_vec()
    }
}

/// Straight parts of a line, the longest first.
fn parts(line: &[Point]) -> Vec<usize> {
    let length = |&index: &usize| distance_between(line[index], line[index + 1]);
    let mut order: Vec<usize> = (0..line.len().saturating_sub(1)).collect();
    order.sort_by(|a, b| length(b).total_cmp(&length(a)));
    order.truncate(MAX_PARTS);
    order
}

/// Makes a line longer by `gain`, with as few and as low teeth as fit. `clear` tells whether a tooth can be where it is; the
/// first argument is the straight part that it is on. Gives what is still missing.
pub(super) fn lengthen(
    line: &mut Vec<Point>,
    mut gain: f64,
    teeth: Teeth,
    clear: &Clear<'_>,
) -> f64 {
    // A tooth has a least gain. What is left for bumps after a row is less.
    let least = teeth.gain(teeth.least());
    let original = line.clone();
    let mut rows: Vec<(usize, Vec<Point>)> = Vec::new();
    for index in parts(&original) {
        if gain < least {
            break;
        }
        let part = Part::new(original[index], original[index + 1]);
        let ends = [original[index], original[index + 1]];
        let test = |tooth: &[Point]| clear(&original, ends, tooth);
        let Some((points, gained)) = row(part, gain, teeth, &test) else {
            continue;
        };
        gain -= gained;
        rows.push((index, points));
    }
    rows.sort_by_key(|row| std::cmp::Reverse(row.0));
    for (index, points) in rows {
        line.splice((index + 1)..=index, points);
    }
    gain.max(0.0)
}

/// One row of teeth of the same height.
fn row(
    part: Part,
    gain: f64,
    teeth: Teeth,
    clear: &dyn Fn(&[Point]) -> bool,
) -> Option<(Vec<Point>, f64)> {
    let pitch = teeth.pitch;
    let slots = ((part.length - pitch) / (2.0 * pitch)).floor() as usize;
    if slots == 0 {
        return None;
    }
    let first = part.length / 2.0 - (slots as f64 * 2.0 - 1.0) * pitch / 2.0;
    let place = |slot: usize| first + slot as f64 * 2.0 * pitch;
    let lowest = teeth
        .height(gain / slots as f64)
        .clamp(teeth.least(), teeth.most);
    let mut best: Option<(Vec<(usize, f64)>, f64)> = None;
    for level in 0..=LEVELS {
        let height = lowest * (teeth.most / lowest).powf(f64::from(level) / f64::from(LEVELS));
        let wanted = (gain / teeth.gain(height)).ceil().max(1.0) as usize;
        let mut found = Vec::new();
        let mut side = 1.0;
        for slot in 0..slots {
            for candidate in [side, -side] {
                if clear(&part.tooth(teeth, place(slot), candidate, height)) {
                    side = candidate;
                    found.push((slot, side));
                    break;
                }
            }
            if found.len() == wanted {
                break;
            }
        }
        let gained = found.len() as f64 * teeth.gain(height);
        if best
            .as_ref()
            .is_none_or(|(found, height)| found.len() as f64 * teeth.gain(*height) < gained)
        {
            best = Some((found, height));
        }
        if gained >= gain {
            break;
        }
    }
    let (mut found, highest) = best.filter(|(found, _)| !found.is_empty())?;
    // Fewer teeth where they would be too low, and no more than the length that is missing.
    let most = (gain / teeth.gain(teeth.least())).floor().max(1.0) as usize;
    found.truncate(most);
    let exact = teeth.height(gain / found.len() as f64);
    let build = |height: f64| -> Vec<Vec<Point>> {
        let tooth = |&(slot, side): &(usize, f64)| part.tooth(teeth, place(slot), side, height);
        found.iter().map(tooth).collect()
    };
    let row = build(exact);
    if (teeth.least()..=teeth.most).contains(&exact) && row.iter().all(|tooth| clear(tooth)) {
        return Some((row.concat(), found.len() as f64 * teeth.gain(exact)));
    }
    // Something is inside the high teeth: as many of those as are not too long.
    let count = ((gain / teeth.gain(highest)).floor() as usize).min(found.len());
    (count > 0).then(|| {
        let row = build(highest)[..count].concat();
        (row, count as f64 * teeth.gain(highest))
    })
}

/// Makes a line longer by `gain`, with bumps of 45 degrees up to `height` high on the given sides. Gives what is still missing.
pub(super) fn bump(
    line: &mut Vec<Point>,
    gain: f64,
    height: f64,
    sides: &[f64],
    clear: &Clear<'_>,
) -> f64 {
    if gain <= 0.0 {
        return 0.0;
    }
    let count = (gain / (BUMP * height)).ceil();
    let exact = gain / count / BUMP;
    let (top, space) = (2.0 * height, 2.0 * height);
    let width = 2.0 * exact + top;
    let original = line.clone();
    let mut left = count as usize;
    let mut rows: Vec<(usize, Vec<Point>)> = Vec::new();
    for index in parts(&original) {
        let ends = [original[index], original[index + 1]];
        let part = Part::new(ends[0], ends[1]);
        let mut points = Vec::new();
        let mut at = space;
        while left > 0 && at + width + space <= part.length {
            let shape = |side: f64| {
                [
                    (at, 0.0),
                    (at + exact, exact),
                    (at + exact + top, exact),
                    (at + width, 0.0),
                ]
                .map(|(along, height)| part.at(along, side, height))
            };
            let mut shapes = sides.iter().map(|&side| shape(side));
            if let Some(shape) = shapes.find(|shape| clear(&original, ends, shape)) {
                points.extend(shape);
                left -= 1;
                at += width + space;
            } else {
                at += height;
            }
        }
        if !points.is_empty() {
            rows.push((index, points));
        }
        if left == 0 {
            break;
        }
    }
    rows.sort_by_key(|row| std::cmp::Reverse(row.0));
    for (index, points) in rows {
        line.splice((index + 1)..=index, points);
    }
    left as f64 * exact * BUMP
}

#[cfg(test)]
mod tests {
    use super::*;

    fn length(line: &[Point]) -> f64 {
        line.windows(2)
            .map(|ends| distance_between(ends[0], ends[1]))
            .sum()
    }

    const TEETH: Teeth = Teeth {
        pitch: 600_000.0,
        most: 3_000_000.0,
    };

    /// AR-LEN-3
    #[test]
    fn a_line_gets_the_length_that_it_misses() {
        for end in [[20_000_000, 0], [14_000_000, 14_000_000]] {
            for gain in [1_000_000.0, 2_345_678.0, 9_000_000.0, 30_000_000.0] {
                let mut line = vec![[0, 0], end];
                let before = length(&line);
                assert_eq!(lengthen(&mut line, gain, TEETH, &|_, _, _| true), 0.0);
                let gained = length(&line) - before;
                assert!((gained - gain).abs() < 100.0, "{gained} for {gain}");
            }
            let mut line = vec![[0, 0], end];
            let little = 300_000.0;
            assert_eq!(lengthen(&mut line, little, TEETH, &|_, _, _| true), little);
            assert_eq!(line, [[0, 0], end]);
        }
    }

    /// AR-LEN-3
    #[test]
    fn teeth_go_where_there_is_room() {
        let mut line = vec![[0, 0], [20_000_000, 0]];
        // Nothing above the line, and nothing below it in the first half.
        let clear = |_: &[Point], _: [Point; 2], tooth: &[Point]| {
            tooth
                .iter()
                .all(|at| at[1] <= 0 && (at[1] == 0 || at[0] > 10_000_000))
        };
        assert_eq!(lengthen(&mut line, 8_000_000.0, TEETH, &clear), 0.0);
        assert!((length(&line) - 28_000_000.0).abs() < 100.0);
        assert!(clear(&[], [[0, 0]; 2], &line));
    }

    /// AR-DP-6
    #[test]
    fn small_bumps_on_one_side() {
        let mut line = vec![[0, 0], [5_000_000, 0], [8_000_000, 3_000_000]];
        let before = length(&line);
        let missing = bump(&mut line, 300_000.0, 200_000.0, &[1.0], &|_, _, _| true);
        assert_eq!(missing, 0.0);
        assert!((length(&line) - before - 300_000.0).abs() < 50.0);
        assert!(line.iter().all(|at| at[1] >= 0));
    }
}
