//! Thread (IEEE 802.15.4 mesh) as the alternative to Wi-Fi: what the
//! firmware's `infra::thread` needs that isn't radio or OpenThread - the
//! operational dataset from the provisioning form, how the configured MQTT
//! host is reached over the mesh, and which of the node's addresses to use.
//!
//! The gate controller is an ordinary Thread end device. The MQTT broker is
//! reached through a border router, e.g. the one of Home Assistant.

use alloc::string::String;
use alloc::vec::Vec;
use core::net::{IpAddr, Ipv4Addr, Ipv6Addr};

use serde::{Deserialize, Serialize};

/// The most an operational dataset can take (Thread specification).
pub const MAX_DATASET_LEN: usize = 254;

/// The TLVs a node needs to join the network: type and length (0: any).
const REQUIRED_TLVS: [(u8, u8); 7] = [
    (0, 3),  // channel
    (1, 2),  // PAN ID
    (2, 8),  // extended PAN ID
    (3, 0),  // network name
    (5, 16), // network key
    (7, 8),  // mesh-local prefix
    (14, 8), // active timestamp
];

/// Decodes an "active operational dataset" as Home Assistant or
/// `ot-ctl dataset active -x` shows it: the TLVs in hex. Whitespace around
/// and in it is ignored, as it easily gets in when copying.
///
/// Returns a human-readable error for the provisioning form.
pub fn parse_dataset(hex: &str) -> Result<Vec<u8>, &'static str> {
    let mut digits = hex.chars().filter(|c| !c.is_whitespace());
    let mut tlvs = Vec::new();
    while let Some(high) = digits.next() {
        let low = digits
            .next()
            .ok_or("Thread dataset has an odd number of hex digits")?;
        match (high.to_digit(16), low.to_digit(16)) {
            (Some(high), Some(low)) => tlvs.push((high << 4 | low) as u8),
            _ => return Err("Thread dataset must be hexadecimal"),
        }
        if tlvs.len() > MAX_DATASET_LEN {
            return Err("Thread dataset is too long");
        }
    }

    let mut found = [false; REQUIRED_TLVS.len()];
    let mut rest = tlvs.as_slice();
    while let [kind, len, tail @ ..] = rest {
        if tail.len() < *len as usize {
            return Err("Thread dataset is incomplete");
        }
        if let Some(i) = REQUIRED_TLVS.iter().position(|(k, _)| k == kind) {
            if REQUIRED_TLVS[i].1 != 0 && REQUIRED_TLVS[i].1 != *len {
                return Err("Thread dataset is invalid");
            }
            found[i] = true;
        }
        rest = &tail[*len as usize..];
    }
    if !rest.is_empty() || found.contains(&false) {
        return Err("Thread dataset is incomplete");
    }
    Ok(tlvs)
}

/// How to reach the configured MQTT host from the IPv6-only mesh.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Broker {
    /// Directly.
    V6(Ipv6Addr),
    /// Through the border router's NAT64.
    V4(Ipv4Addr),
    /// After asking the border router's DNS server for this name.
    Name(String),
}

impl Broker {
    /// Names in `.local` (mDNS) aren't known to DNS, but the border router
    /// answers for them in its own domain, `default.service.arpa`.
    pub fn new(host: &str) -> Self {
        match host.parse() {
            Ok(IpAddr::V6(addr)) => Broker::V6(addr),
            Ok(IpAddr::V4(addr)) => Broker::V4(addr),
            Err(_) => {
                let name = host.trim_end_matches('.');
                let local = name
                    .len()
                    .checked_sub(".local".len())
                    .and_then(|at| name.split_at_checked(at))
                    .filter(|(label, suffix)| {
                        !label.is_empty() && suffix.eq_ignore_ascii_case(".local")
                    });
                Broker::Name(match local {
                    Some((label, _)) => [label, ".default.service.arpa"].concat(),
                    None => name.into(),
                })
            }
        }
    }
}

/// The address to talk to the broker from, with its prefix length: one the
/// border router gave out, which the world outside the mesh can answer to.
/// `None` until there is one (the node just isn't reachable yet).
pub fn routable_address(
    addresses: impl IntoIterator<Item = (Ipv6Addr, u8)>,
    mesh_local_prefix: [u8; 8],
) -> Option<(Ipv6Addr, u8)> {
    addresses.into_iter().find(|(addr, _)| {
        !addr.is_unicast_link_local()
            && !addr.is_multicast()
            && !addr.is_unspecified()
            && !addr.is_loopback()
            && addr.octets()[..8] != mesh_local_prefix
    })
}

/// What OpenThread wants to keep across a reboot, as key/value pairs: the
/// dataset as the network last updated it, the node's identity and - above
/// all - its frame counters, without which its neighbours would take it for
/// a replay after a reboot.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct ThreadSettings(pub Vec<(u16, Vec<u8>)>);

impl sequential_storage::map::PostcardValue<'_> for ThreadSettings {}

#[cfg(test)]
pub(crate) mod tests;
