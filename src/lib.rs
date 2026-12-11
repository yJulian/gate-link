//! The MQTT firmware: Wi-Fi, provisioning and MQTT with Home Assistant
//! discovery around the local gate control of the `gate-board` crate. (The
//! Matter firmware is `matter/`.)

#![no_std]
#![feature(impl_trait_in_assoc_type)]

extern crate alloc;

pub mod app;
pub mod infra;
