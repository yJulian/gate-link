//! Provisioned device configuration: the network (Wi-Fi or Thread) and MQTT broker settings,
//! persisted to flash (see [`crate::storage`]) and collected via the firmware's
//! provisioning HTTP form (`infra::provisioning_http`) when none is stored yet.

use alloc::string::String;
use alloc::vec::Vec;
use serde::{Deserialize, Serialize};

use crate::thread::parse_dataset;

pub const MAX_SSID_LEN: usize = 32;
pub const MAX_PSK_LEN: usize = 64;
pub const MAX_HOST_LEN: usize = 128;
pub const MAX_CRED_LEN: usize = 64;

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct AppConfig {
    pub network: Network,
    pub mqtt_host: String,
    pub mqtt_port: u16,
    pub mqtt_username: Option<String>,
    pub mqtt_password: Option<String>,
}

impl sequential_storage::map::PostcardValue<'_> for AppConfig {}

/// How the device reaches the broker: the one radio does either.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum Network {
    Wifi {
        ssid: String,
        password: String,
    },
    /// The Thread network's operational dataset (TLVs, see [`parse_dataset`]).
    Thread {
        dataset: Vec<u8>,
    },
}

/// Raw fields as submitted by the provisioning HTML form.
#[derive(Debug, Deserialize)]
pub struct SubmittedForm {
    #[serde(default)]
    pub ssid: String,
    #[serde(default)]
    pub wifi_password: String,
    #[serde(default)]
    pub thread_dataset: String,
    pub mqtt_host: String,
    pub mqtt_port: u16,
    #[serde(default)]
    pub mqtt_username: String,
    #[serde(default)]
    pub mqtt_password: String,
}

impl SubmittedForm {
    /// Validates field lengths and turns blank optional fields into `None`.
    ///
    /// Returns a human-readable error to show back in the re-rendered form on failure.
    pub fn into_config(self) -> Result<AppConfig, &'static str> {
        let network = match (self.ssid.is_empty(), self.thread_dataset.trim().is_empty()) {
            (true, true) => return Err("Enter a Wi-Fi SSID or a Thread dataset"),
            (false, false) => {
                return Err("Enter either a Wi-Fi SSID or a Thread dataset, not both");
            }
            (true, false) => Network::Thread {
                dataset: parse_dataset(&self.thread_dataset)?,
            },
            (false, true) => {
                if self.ssid.len() > MAX_SSID_LEN {
                    return Err("SSID is too long");
                }
                if self.wifi_password.len() > MAX_PSK_LEN {
                    return Err("Wi-Fi password is too long");
                }
                Network::Wifi {
                    ssid: self.ssid,
                    password: self.wifi_password,
                }
            }
        };
        if self.mqtt_host.is_empty() {
            return Err("MQTT host must not be empty");
        }
        if self.mqtt_host.len() > MAX_HOST_LEN {
            return Err("MQTT host is too long");
        }
        if self.mqtt_username.len() > MAX_CRED_LEN || self.mqtt_password.len() > MAX_CRED_LEN {
            return Err("MQTT credentials are too long");
        }

        Ok(AppConfig {
            network,
            mqtt_host: self.mqtt_host,
            mqtt_port: self.mqtt_port,
            mqtt_username: (!self.mqtt_username.is_empty()).then_some(self.mqtt_username),
            mqtt_password: (!self.mqtt_password.is_empty()).then_some(self.mqtt_password),
        })
    }
}

#[cfg(test)]
mod tests;
