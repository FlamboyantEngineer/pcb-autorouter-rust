//! A made-up board: a controller without leads, a memory in a grid array, capacitors, a header and a
//! differential pair on four layers with two planes. The pictures of the README show it.

use ecad_model::Point;
use ecad_model::board::{Board, Component, Drill, Pad, PadKind, PadShape, Zone};
use ecad_model::geometry::{Contour, Size, mm};
use ecad_model::layer::{Layer, LayerSpan, Side};
use pcb_autorouter::board::{BoardOptions, NetRule, Pairs};

const WIDTH: f64 = 30.0;
const HEIGHT: f64 = 22.0;

/// Fine tracks on a 0.1 mm grid.
pub fn options() -> BoardOptions {
    let rules = |width, via, drill| NetRule {
        track_width: mm(width),
        clearance: mm(0.12),
        via_diameter: mm(via),
        via_drill: mm(drill),
        pair: None,
    };
    BoardOptions {
        rules: rules(0.12, 0.45, 0.2),
        net_rules: ["GND", "+3V3"]
            .map(|name| (name.to_owned(), rules(0.25, 0.5, 0.25)))
            .into(),
        grid: mm(0.1),
        pairs: Pairs::Coupled {
            gap: Some(mm(0.18)),
        },
        max_ripups: 16,
        // The pad under the controller.
        vias_in_pads: vec![32],
        ..BoardOptions::default()
    }
}

struct Builder(Board);

impl Builder {
    fn part(&mut self, name: &str, footprint: &str, x: f64, y: f64, rotation: f64) -> usize {
        self.0.components.push(Component {
            designator: name.to_owned(),
            footprint: footprint.to_owned(),
            position: Point::from_mm(x, y),
            rotation,
            side: Side::Top,
            ..Component::default()
        });
        self.0.components.len() - 1
    }

    fn pad(&mut self, part: usize, at: [f64; 2], size: [f64; 2], shape: PadShape, net: &str) {
        let component = &self.0.components[part];
        let (position, rotation) = (
            component.local_to_board(Point::from_mm(at[0], at[1])),
            component.rotation,
        );
        let net = (!net.is_empty()).then(|| self.0.intern_net(net));
        let number = self
            .0
            .pads
            .iter()
            .filter(|pad| pad.component == Some(part))
            .count()
            + 1;
        self.0.pads.push(Pad {
            component: Some(part),
            number: number.to_string(),
            position,
            rotation,
            shape,
            size: Size::new(mm(size[0]), mm(size[1])),
            copper: Some(LayerSpan {
                from: Layer::TOP_COPPER,
                to: Layer::TOP_COPPER,
            }),
            mask: [true, false],
            net,
            ..Pad::default()
        });
    }

    fn two_pads(&mut self, name: &str, x: f64, y: f64, rotation: f64, nets: [&str; 2]) {
        let part = self.part(name, "C_0402", x, y, rotation);
        for (side, net) in [-0.5, 0.5].into_iter().zip(nets) {
            let shape = PadShape::RoundRect {
                corner_radius: mm(0.1),
            };
            self.pad(part, [side, 0.0], [0.55, 0.6], shape, net);
        }
    }
}

/// The board without any track.
pub fn board() -> Board {
    let area = Contour::rounded_rect(Point::ZERO, Point::from_mm(WIDTH, HEIGHT), mm(1.5));
    let mut b = Builder(Board {
        copper_layer_count: 4,
        outlines: vec![area.clone()],
        ..Board::default()
    });

    // The controller: 8 pads on each side, counter-clockwise from the left.
    let mcu = b.part("U1", "QFN-32_5x5mm", 12.55, 12.55, 0.0);
    let sides = [
        ["SDA", "SCL", "RX", "", "+3V3", "EN", "IO0", "IO1"],
        ["USB_P", "USB_N", "LED", "", "+3V3", "", "", ""],
        ["WE", "CLK", "CS", "D6", "D7", "D4", "D5", "D2"],
        ["D3", "D0", "D1", "+3V3", "A1", "A2", "A3", "A4"],
    ];
    for (side, nets) in sides.iter().enumerate() {
        for (index, net) in nets.iter().enumerate() {
            let along = index as f64 * 0.5 - 1.75;
            let (at, size) = match side {
                0 => ([-2.45, -along], [0.8, 0.26]),
                1 => ([along, -2.45], [0.26, 0.8]),
                2 => ([2.45, along], [0.8, 0.26]),
                _ => ([-along, 2.45], [0.26, 0.8]),
            };
            b.pad(mcu, at, size, PadShape::Rect, net);
        }
    }
    b.pad(mcu, [0.0, 0.0], [3.2, 3.2], PadShape::Rect, "GND");

    // The memory: 6 by 6 balls.
    let memory = b.part("U2", "BGA-36_5.6x5.6mm_0.8mm", 25.5, 12.5, 0.0);
    let rows = [
        ["D0", "D1", "GND", "+3V3", "A1", "A2"],
        ["D2", "D3", "GND", "+3V3", "", "A3"],
        ["D4", "D5", "GND", "GND", "", "A4"],
        ["D6", "D7", "+3V3", "GND", "", ""],
        ["CLK", "CS", "+3V3", "GND", "", ""],
        ["WE", "", "GND", "+3V3", "", ""],
    ];
    for (row, nets) in rows.iter().enumerate() {
        for (column, net) in nets.iter().enumerate() {
            let at = [column as f64 * 0.8 - 2.0, 2.0 - row as f64 * 0.8];
            b.pad(memory, at, [0.4, 0.4], PadShape::Circle, net);
        }
    }

    b.two_pads("C1", 7.6, 12.8, 180.0, ["+3V3", "GND"]);
    b.two_pads("C2", 12.8, 7.6, 270.0, ["+3V3", "GND"]);
    b.two_pads("C3", 12.8, 17.5, 90.0, ["+3V3", "GND"]);
    b.two_pads("R1", 7.0, 18.5, 0.0, ["+3V3", "SDA"]);
    b.two_pads("R2", 7.0, 20.0, 0.0, ["+3V3", "SCL"]);
    b.two_pads("R3", 19.0, 4.5, 0.0, ["LED", "LED_A"]);
    b.two_pads("D1", 22.0, 4.5, 0.0, ["LED_A", "GND"]);

    // The header: plated holes.
    let header = b.part("J1", "PinHeader_2x05", 3.2, 12.0, 0.0);
    let pins = [
        "+3V3", "GND", "SDA", "SCL", "RX", "", "EN", "", "IO0", "IO1",
    ];
    for (index, net) in pins.into_iter().enumerate() {
        let at = [
            (index % 2) as f64 * 2.54 - 1.27,
            5.08 - (index / 2) as f64 * 2.54,
        ];
        b.pad(header, at, [1.7, 1.7], PadShape::Circle, net);
        let pad = b.0.pads.last_mut().expect("just added");
        pad.kind = PadKind::ThroughHole;
        pad.copper = Some(LayerSpan::THROUGH);
        pad.mask = [true; 2];
        pad.drill = Some(Drill {
            diameter: mm(1.0),
            plated: true,
            ..Drill::default()
        });
    }

    // The pair ends in two pads as far apart as those of the controller.
    let usb = b.part("J2", "Pads", 11.05, 2.0, 0.0);
    for (x, net) in [
        (-1.75, "GND"),
        (-0.25, "USB_P"),
        (0.25, "USB_N"),
        (1.75, "GND"),
    ] {
        b.pad(usb, [x, 0.0], [0.3, 1.4], PadShape::Rect, net);
    }

    for (layer, net) in [(1, "GND"), (2, "+3V3")] {
        let net = b.0.intern_net(net);
        b.0.zones.push(Zone {
            settings: None,
            layer: Layer::Copper(layer),
            net: Some(net),
            outline: area
                .inset(mm(0.4), 1_000.0)
                .expect("smaller than the board"),
            holes: Vec::new(),
            fill: Vec::new(),
            priority: 0,
            keepout: None,
            component: None,
            name: None,
            id: None,
        });
    }
    for net in &mut b.0.nets {
        net.class = Some("Default".to_owned());
    }
    b.0
}
