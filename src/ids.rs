//! Identity vocabulary shared by every layer.
//!
//! A frame is identified by *where* it came from (`EndpointId`) and *who* sent
//! it (`sysid`). Neither is globally unique on its own: two different networks
//! can both host a vehicle with `sysid = 1`, so routing always uses the pair
//! (`VehicleKey`).

/// One configured MAVLink endpoint (a UDP bind/connect address).
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, PartialOrd, Ord)]
pub struct EndpointId(pub u8);

impl EndpointId {
    /// The primary live endpoint (single-endpoint deployments).
    pub const MAIN: EndpointId = EndpointId(0);
    /// Synthetic endpoint used by `--replay` (no real socket exists).
    pub const REPLAY: EndpointId = EndpointId(u8::MAX);
}

/// A vehicle as seen from one endpoint: `(endpoint, sysid)`.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, PartialOrd, Ord)]
pub struct VehicleKey {
    pub endpoint: EndpointId,
    pub sysid: u8,
}

impl VehicleKey {
    /// Key used for events produced by `--replay`.
    pub const REPLAY: VehicleKey = VehicleKey {
        endpoint: EndpointId::REPLAY,
        sysid: 1,
    };

    /// True when commands may target this vehicle. `sysid = 0` means "not
    /// identified yet" and `255` is the GCS itself — neither is commandable.
    pub fn is_commandable(&self) -> bool {
        self.sysid != 0 && self.sysid != 255
    }

    /// Short operator-facing label, e.g. `SYS 1`.
    pub fn label(&self) -> String {
        format!("SYS {}", self.sysid)
    }
}

/// Routing target for one event: a specific vehicle, or the link itself.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum Scope {
    Vehicle(VehicleKey),
    Endpoint(EndpointId),
}

impl Scope {
    pub fn vehicle(key: VehicleKey) -> Self {
        Scope::Vehicle(key)
    }

    pub fn endpoint(id: EndpointId) -> Self {
        Scope::Endpoint(id)
    }

    pub fn key(&self) -> Option<VehicleKey> {
        match self {
            Scope::Vehicle(k) => Some(*k),
            Scope::Endpoint(_) => None,
        }
    }
}
