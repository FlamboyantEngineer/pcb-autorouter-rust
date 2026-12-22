use std::fmt;

/// Why a job gave no reply. A net that cannot be routed is not an error: it is in
/// [`Reply::unresolved`](crate::Reply::unresolved).
///
/// [`Display`](fmt::Display) gives the message. An error also converts into it, so `?` works in a
/// function that returns `Result<_, String>`.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// The request breaks a rule of [`Request`](crate::Request). Holds the message.
    Invalid(String),
    /// The GPU is missing or failed. Holds the message.
    Gpu(String),
    /// The job was stopped with a [`CancelToken`](crate::CancelToken).
    Cancelled,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(text) | Self::Gpu(text) => f.write_str(text),
            Self::Cancelled => f.write_str("routing was cancelled"),
        }
    }
}

impl std::error::Error for Error {}

impl From<Error> for String {
    fn from(error: Error) -> Self {
        error.to_string()
    }
}
