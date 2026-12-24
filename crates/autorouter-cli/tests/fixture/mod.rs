//! Synthetic file fixtures only. Never adopt a directory left by an older test.

use std::{
    fs::{self, File},
    io::{self, Write},
    path::{Path, PathBuf},
    sync::atomic::{AtomicU64, Ordering},
};

const OWNER: &[u8] = b"autorouter-cli synthetic spool v1\n";

pub struct Fixture {
    path: PathBuf,
    // Prevent a second runner from reaping this job if the first runner is killed.
    lease: Option<File>,
}

impl Fixture {
    pub fn new() -> Self {
        Self::in_root(std::env::var_os("PCB_TEST_TMPDIR").map(PathBuf::from))
    }

    pub fn in_root(managed: Option<PathBuf>) -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let lease = managed.as_ref().map(|root| {
            let workspace = Path::new(env!("CARGO_MANIFEST_DIR"))
                .parent()
                .unwrap()
                .parent()
                .unwrap();
            assert_eq!(root.parent(), Some(workspace));
            assert_eq!(
                root.canonicalize().unwrap(),
                workspace
                    .canonicalize()
                    .unwrap()
                    .join(root.file_name().unwrap())
            );
            for name in [".owner", ".lease"] {
                let path = root.join(name);
                assert!(path.symlink_metadata().unwrap().is_file());
                assert_eq!(
                    path.canonicalize().unwrap(),
                    root.canonicalize().unwrap().join(name)
                );
            }
            let file = File::open(root.join(".lease")).unwrap();
            file.try_lock_shared().unwrap();
            file
        });
        let id = NEXT.fetch_add(1, Ordering::Relaxed);
        let pid = std::process::id();
        let path = if let Some(root) = managed {
            root.join(format!("job-{pid}-{id}"))
        } else {
            // An older standalone runner has no fixture manager.
            let nonce = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos();
            std::env::temp_dir()
                .canonicalize()
                .unwrap()
                .join(format!("pcb-test-{pid}-{id}-{nonce}"))
        };
        fs::create_dir(&path).unwrap();
        if lease.is_none() {
            File::create_new(path.join(".owner"))
                .unwrap()
                .write_all(OWNER)
                .unwrap();
        }
        Self { path, lease }
    }

    // A standalone runner cannot vouch for other files in the OS temporary directory.
    fn remove_standalone(&self) -> io::Result<()> {
        if self.path.canonicalize()? != self.path {
            return Err(io::Error::other("redirected fixture directory"));
        }
        let mut files = Vec::new();
        for entry in self.path.read_dir()? {
            let entry = entry?;
            if !entry.path().symlink_metadata()?.is_file()
                || !matches!(
                    entry.file_name().to_str(),
                    Some(".owner" | "request.json" | "result.json" | "result.json.part")
                )
            {
                return Err(io::Error::other("unexpected fixture entry"));
            }
            let file = File::open(entry.path())?;
            if entry.file_name() == ".owner" && fs::read(entry.path())? != OWNER {
                return Err(io::Error::other("unknown fixture owner"));
            }
            file.try_lock()?;
            files.push((entry.path(), file));
        }
        let marker = self.path.join(".owner");
        if !files.iter().any(|(path, _)| *path == marker) {
            return Err(io::Error::other("missing fixture owner"));
        }
        for (path, _) in &files {
            if *path != marker {
                fs::remove_file(path)?;
            }
        }
        fs::remove_file(marker)?;
        // Windows finishes deleting the files once the last handle is closed.
        drop(files);
        fs::remove_dir(&self.path)
    }
}

impl std::ops::Deref for Fixture {
    type Target = Path;

    fn deref(&self) -> &Path {
        &self.path
    }
}

impl AsRef<Path> for Fixture {
    fn as_ref(&self) -> &Path {
        &self.path
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        if self.lease.is_none()
            && let Err(error) = self.remove_standalone()
        {
            eprintln!("Keeping routing fixture {}: {error}", self.path.display());
        }
    }
}
