//! Vehicle classes, and the sets of them a lane allows (see "Vehicle classes"
//! in `docs/DESIGN.md`), as SUMO's vehicle classes and lane permissions are.
//! A class restricts which lanes a vehicle may use, and says whether it runs on
//! rails: the searches, merges and junctions see every vehicle on a lane,
//! allowed or not.

/// What kind of vehicle it is, for which lanes it may use.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum VehicleClass {
    /// A passenger car.
    #[default]
    Car,
    /// A heavy goods vehicle.
    Truck,
    /// A bus.
    Bus,
    /// A tram, on rails.
    Tram,
}

impl VehicleClass {
    /// Every class, in the order of their bits in a [`Classes`].
    pub const ALL: [VehicleClass; 4] = [
        VehicleClass::Car,
        VehicleClass::Truck,
        VehicleClass::Bus,
        VehicleClass::Tram,
    ];

    /// Its place in [`VehicleClass::ALL`].
    pub const fn index(self) -> usize {
        self as usize
    }

    /// The gauge of the rails it runs on, between their inner faces, in
    /// meters, if it runs on rails: its rear axle, or bogie, kept on its track
    /// a wheelbase behind its front, rather than trailing it, and it never
    /// changes lanes. A tram runs on standard gauge, as Melbourne's do.
    pub const fn gauge(self) -> Option<f64> {
        match self {
            VehicleClass::Tram => Some(1.435),
            VehicleClass::Car | VehicleClass::Truck | VehicleClass::Bus => None,
        }
    }
}

/// A set of vehicle classes, as the classes a lane allows: a bitmask.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Classes(u8);

impl Classes {
    /// No class.
    pub const NONE: Classes = Classes(0);
    /// Every class.
    pub const ALL: Classes = Classes(0b1111);
    /// Every class but trams: a lane's by default.
    pub const ALL_BUT_TRAMS: Classes = Classes(0b0111);
    /// Trams alone: a tram track of its own.
    pub const TRAMS: Classes = Classes(1 << VehicleClass::Tram as u8);

    /// Just `class`.
    pub const fn only(class: VehicleClass) -> Classes {
        Classes(1 << class as u8)
    }

    /// Whether it holds `class`.
    pub const fn contains(self, class: VehicleClass) -> bool {
        self.0 & (1 << class as u8) != 0
    }

    /// The classes both hold.
    pub const fn and(self, other: Classes) -> Classes {
        Classes(self.0 & other.0)
    }

    /// The classes either holds.
    pub const fn or(self, other: Classes) -> Classes {
        Classes(self.0 | other.0)
    }

    /// Whether it holds no class.
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }
}

impl Default for Classes {
    fn default() -> Self {
        Classes::ALL_BUT_TRAMS
    }
}

impl FromIterator<VehicleClass> for Classes {
    /// The set of the classes given.
    fn from_iter<I: IntoIterator<Item = VehicleClass>>(classes: I) -> Self {
        classes
            .into_iter()
            .fold(Classes::NONE, |set, class| set.or(Classes::only(class)))
    }
}
