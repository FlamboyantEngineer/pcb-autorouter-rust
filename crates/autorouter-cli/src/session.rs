//! Many jobs in one process, so that the GPU stays open.

use std::{
    fs::{self, File, Metadata, OpenOptions},
    io::{self, BufRead, BufReader, BufWriter, Read, Write},
    path::Path,
};

use serde::Serialize;

use pcb_autorouter::{Reply, Router, VERSION};

use crate::{MAX_INPUT, read_request, report, report_error, route, router};

const REQUEST: &str = "request.json";
const RESULT: &str = "result.json";
const RESULT_PART: &str = "result.json.part";
const MAX_COMMAND: u64 = b"route\r\n".len() as u64;
const MAX_RESULT: u64 = 128 * 1024 * 1024;

pub fn run() -> Result<(), String> {
    let mut input = BufReader::new(io::stdin().lock());
    let mut output = io::stdout().lock();
    let mut router = router()?;
    signal(&mut output, b"ready\n")?;
    loop {
        let mut command = Vec::new();
        input
            .by_ref()
            .take(MAX_COMMAND + 1)
            .read_until(b'\n', &mut command)
            .map_err(|error| format!("read session command: {error}"))?;
        if command.is_empty() {
            return Ok(());
        }
        if command != b"route\n" && command != b"route\r\n" {
            return Err("invalid routing session command".to_owned());
        }
        require_empty_result()?;
        let response = respond(Path::new(""), job(&mut router), MAX_RESULT)?;
        report(&"session-job-end");
        signal(&mut output, response)?;
    }
}

fn signal(output: &mut impl Write, bytes: &[u8]) -> Result<(), String> {
    output
        .write_all(bytes)
        .and_then(|()| output.flush())
        .map_err(|error| format!("write session response: {error}"))
}

fn job(router: &mut Router) -> Result<Reply, String> {
    let metadata =
        fs::symlink_metadata(REQUEST).map_err(|error| format!("read {REQUEST}: {error}"))?;
    if !metadata.is_file() || is_reparse_point(&metadata) {
        return Err(format!("{REQUEST} is not a regular spool file"));
    }
    if metadata.len() > MAX_INPUT {
        return Err("request exceeds 32 MiB".to_owned());
    }
    let input = File::open(REQUEST).map_err(|error| format!("open {REQUEST}: {error}"))?;
    Ok(route(router, &read_request(input)?)?)
}

fn is_reparse_point(metadata: &Metadata) -> bool {
    #[cfg(windows)]
    {
        use std::os::windows::fs::MetadataExt;
        metadata.file_attributes() & 0x400 != 0
    }
    #[cfg(not(windows))]
    {
        metadata.file_type().is_symlink()
    }
}

fn require_empty_result() -> Result<(), String> {
    for path in [RESULT, RESULT_PART] {
        match fs::symlink_metadata(path) {
            Err(error) if error.kind() == io::ErrorKind::NotFound => {}
            Err(error) => return Err(format!("check {path}: {error}")),
            Ok(_) => return Err(format!("stale routing session spool file {path}")),
        }
    }
    Ok(())
}

/// Publish a job's reply, or an error reply when the reply itself cannot be
/// published, so an oversized reply fails only its own job.
pub(crate) fn respond(
    root: &Path,
    outcome: Result<impl Serialize, String>,
    limit: u64,
) -> Result<&'static [u8], String> {
    let error = match outcome.map(|reply| publish(root, &reply, limit)) {
        Ok(Ok(())) => return Ok(b"ok\n"),
        Ok(Err(error)) | Err(error) => error,
    };
    report_error(&error);
    publish(
        root,
        &serde_json::json!({"version": VERSION, "error": error}),
        limit,
    )?;
    Ok(b"error\n")
}

fn publish(root: &Path, value: &impl Serialize, limit: u64) -> Result<(), String> {
    let part = root.join(RESULT_PART);
    let file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&part)
        .map_err(|error| format!("create {RESULT_PART}: {error}"))?;
    let result = write_result(root, file, value, limit);
    if result.is_err() {
        let _ = fs::remove_file(part);
    }
    result
}

fn write_result(root: &Path, file: File, value: &impl Serialize, limit: u64) -> Result<(), String> {
    let mut output = BoundedOutput {
        writer: BufWriter::new(file),
        remaining: limit,
    };
    serde_json::to_writer(&mut output, value)
        .map_err(|error| format!("write route result: {error}"))?;
    output
        .flush()
        .map_err(|error| format!("flush route result: {error}"))?;
    drop(output);
    fs::rename(root.join(RESULT_PART), root.join(RESULT))
        .map_err(|error| format!("publish {RESULT}: {error}"))
}

struct BoundedOutput {
    writer: BufWriter<File>,
    remaining: u64,
}

impl Write for BoundedOutput {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        if bytes.len() as u64 > self.remaining {
            return Err(io::Error::other("route result exceeds 128 MiB"));
        }
        let written = self.writer.write(bytes)?;
        self.remaining -= written as u64;
        Ok(written)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.writer.flush()
    }
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};

    use super::respond;

    #[test]
    fn session_reply_over_the_result_limit_fails_only_its_own_job() {
        let root =
            std::env::temp_dir().join(format!("pcb-autorouter-respond-{}", std::process::id()));
        std::fs::create_dir_all(&root).unwrap();
        let result = root.join("result.json");
        let read =
            || -> Value { serde_json::from_slice(&std::fs::read(&result).unwrap()).unwrap() };
        let oversized = json!({"version": 1, "tracks": "x".repeat(4096)});
        assert_eq!(respond(&root, Ok(&oversized), 1024).unwrap(), b"error\n");
        assert!(
            read()["error"]
                .as_str()
                .is_some_and(|error| error.contains("exceeds"))
        );
        assert!(!root.join("result.json.part").exists());
        std::fs::remove_file(&result).unwrap();
        assert_eq!(
            respond(&root, Err::<Value, _>("invalid".to_owned()), 1024).unwrap(),
            b"error\n"
        );
        assert_eq!(read(), json!({"version": 1, "error": "invalid"}));
        std::fs::remove_file(&result).unwrap();
        let reply = json!({"version": 1, "tracks": []});
        assert_eq!(respond(&root, Ok(&reply), 1024).unwrap(), b"ok\n");
        assert_eq!(read(), reply);
        std::fs::remove_dir_all(&root).unwrap();
    }
}
