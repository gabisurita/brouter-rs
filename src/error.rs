//! Typed error definitions for `brouter-rs`.

use std::fmt;

/// Error returned by routing, profile parsing, and coordinate parsing operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BrouterError {
    /// Invalid request parameter, waypoint format, or empty leg list.
    InvalidInput(String),
    /// Failed to snap a start or target waypoint onto the routing graph.
    WaypointNotMapped(String),
    /// No passable route could be found between waypoints.
    RouteNotFound(String),
    /// Search exceeded its configured popped-node limit.
    NodeLimitExceeded(usize),
    /// Search exceeded its configured deadline or timeout.
    Timeout,
    /// Search was cancelled by the caller.
    Cancelled,
    /// Profile or expression parsing failure.
    ProfileParse(String),
    /// Underlying filesystem or reader I/O failure.
    Io(String),
}

impl fmt::Display for BrouterError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            BrouterError::InvalidInput(msg)
            | BrouterError::WaypointNotMapped(msg)
            | BrouterError::RouteNotFound(msg)
            | BrouterError::ProfileParse(msg)
            | BrouterError::Io(msg) => f.write_str(msg),
            BrouterError::NodeLimitExceeded(limit) => {
                write!(f, "Search exceeded maximum node limit ({limit})")
            }
            BrouterError::Timeout => f.write_str("Search exceeded timeout"),
            BrouterError::Cancelled => f.write_str("Search cancelled"),
        }
    }
}

impl std::error::Error for BrouterError {}

impl From<std::io::Error> for BrouterError {
    fn from(err: std::io::Error) -> Self {
        BrouterError::Io(err.to_string())
    }
}

impl From<BrouterError> for String {
    fn from(err: BrouterError) -> Self {
        err.to_string()
    }
}
