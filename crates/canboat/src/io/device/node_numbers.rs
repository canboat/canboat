// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Which unique number (of the ISO NAME) each of this computer's nodes
//! has, kept in the state directory. Every canboat node on one computer
//! derives the same number, so of two on one bus the second takes another
//! ([`AddressClaim::renaming`](crate::io::address_claim::AddressClaim)).
//! With the outcome stored, each has the same one next time, whichever
//! starts first.
//!
//! The file is text:
//!
//! ```text
//! machine = 143823
//! socketcan n2k0 address 40 = 143823
//! ebyte tcp://192.168.1.10 address 121 = 998877
//! ```
//!
//! `machine` is the number derived from the computer. When it is another
//! computer's, the state directory was copied, and the rest is ignored: a
//! copied configuration must not copy the NAME.
//!
//! A line, once written, stays, and no two have the same number. So a node
//! that has to use another number for one run, because something else on the
//! bus has its own, is back to its own the next time.

use std::io;
use std::path::{Path, PathBuf};

const FILE: &str = "node-numbers";
const MACHINE: &str = "machine";
/// All ones is the unset value.
const LIMIT: u32 = 0x1f_ffff;

/// What is stored for one node, and where.
#[derive(Debug)]
pub(super) struct NodeNumbers {
    dir: PathBuf,
    /// The number derived from this computer.
    machine: u32,
    node: String,
    /// The node's own stored number.
    pub(super) own: Option<u32>,
    /// The numbers stored for other nodes.
    pub(super) others: Vec<u32>,
}

impl NodeNumbers {
    /// What `dir` holds for the node called `node`; nothing if there is no
    /// (readable) file.
    pub(super) fn load(dir: &Path, machine: u32, node: &str) -> Self {
        let mut numbers = NodeNumbers {
            dir: dir.to_path_buf(),
            machine,
            // One node, one line.
            node: node.replace(|c: char| c.is_control(), " "),
            own: None,
            others: Vec::new(),
        };
        match numbers.read() {
            Ok(lines) => numbers.take(&lines),
            Err(e) => log::warn!("cannot read {}: {e}", numbers.path().display()),
        }
        numbers
    }

    pub(super) fn path(&self) -> PathBuf {
        self.dir.join(FILE)
    }

    pub(super) fn node(&self) -> &str {
        &self.node
    }

    /// Store `number` for this node, unless it has one or another node has
    /// this one. True when it was stored.
    pub(super) fn store(&mut self, number: u32) -> io::Result<bool> {
        if self.own.is_some() || self.others.contains(&number) {
            return Ok(false);
        }
        std::fs::create_dir_all(&self.dir)?;
        // Covers the re-read and the write: another node may just have
        // stored its own.
        let lock = std::fs::File::create(self.dir.join(format!("{FILE}.lock")))?;
        lock_briefly(&lock)?; // released when `lock` is dropped
        // Not over a file that can't be read: it holds others' numbers.
        let mut lines = self.read()?;
        self.take(&lines);
        if self.own.is_some() || self.others.contains(&number) {
            return Ok(false);
        }
        lines.push((self.node.clone(), number));
        let mut text = format!("{MACHINE} = {}\n", self.machine);
        for (node, n) in &lines {
            text.push_str(&format!("{node} = {n}\n"));
        }
        // Renamed into place, so a reader never sees half of it.
        let tmp = self.dir.join(format!(".{FILE}.{}.tmp", std::process::id()));
        std::fs::write(&tmp, text)
            .and_then(|()| std::fs::rename(&tmp, self.path()))
            .inspect_err(|_| {
                let _ = std::fs::remove_file(&tmp);
            })?;
        self.own = Some(number);
        Ok(true)
    }

    /// The nodes' lines, if they are this computer's; none if there is no
    /// file yet.
    fn read(&self) -> io::Result<Vec<(String, u32)>> {
        let text = match std::fs::read_to_string(self.path()) {
            Ok(text) => text,
            Err(e) if e.kind() == io::ErrorKind::NotFound => String::new(),
            Err(e) => return Err(e),
        };
        let mut lines = text.lines().filter_map(|line| {
            // The last one: a device path may hold ` = ` itself.
            let (node, number) = line.rsplit_once(" = ")?;
            let number = number.trim().parse().ok().filter(|&n: &u32| n < LIMIT)?;
            Some((node.trim().to_string(), number))
        });
        if lines.next() != Some((MACHINE.to_string(), self.machine)) {
            return Ok(Vec::new());
        }
        Ok(lines.collect())
    }

    fn take(&mut self, lines: &[(String, u32)]) {
        self.own = None;
        self.others.clear();
        for (node, number) in lines {
            if *node == self.node {
                self.own = Some(*number);
            } else {
                self.others.push(*number);
            }
        }
    }
}

/// Lock `file`, waiting at most 100 ms: the caller is the node's worker,
/// which has a bus to serve, and a stopped process may hold the lock.
fn lock_briefly(file: &std::fs::File) -> io::Result<()> {
    for _ in 0..10 {
        match file.try_lock() {
            Err(std::fs::TryLockError::WouldBlock) => {
                std::thread::sleep(std::time::Duration::from_millis(10));
            }
            result => return result.map_err(io::Error::from),
        }
    }
    file.try_lock().map_err(io::Error::from)
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Dir(PathBuf);

    impl Dir {
        fn new(name: &str) -> Self {
            let dir =
                std::env::temp_dir().join(format!("canboat-node-{name}-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&dir);
            Dir(dir)
        }
    }

    impl Drop for Dir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn each_node_keeps_its_own_number() {
        let dir = Dir::new("own");
        let load = |node| NodeNumbers::load(&dir.0, 5, node);
        let mut a = load("socketcan can0 address 0");
        assert_eq!((a.own, a.others.len()), (None, 0));
        assert!(a.store(5).unwrap());
        assert!(!a.store(6).unwrap(), "stays what it was");
        let mut b = load("candump a = b address 0");
        assert!(!b.store(5).unwrap(), "another node's");
        assert!(b.store(7).unwrap());
        let a = load("socketcan can0 address 0");
        assert_eq!((a.own, a.others), (Some(5), vec![7]));
        let b = load("candump a = b address 0");
        assert_eq!((b.own, b.others), (Some(7), vec![5]));
        let mut names: Vec<_> = std::fs::read_dir(&dir.0)
            .unwrap()
            .map(|e| e.unwrap().file_name().into_string().unwrap())
            .collect();
        names.sort();
        assert_eq!(names, [FILE, &format!("{FILE}.lock")], "no temporary file");
    }

    #[test]
    fn a_number_stored_since_loading_is_seen() {
        let dir = Dir::new("race");
        let mut a = NodeNumbers::load(&dir.0, 5, "a");
        let mut b = NodeNumbers::load(&dir.0, 5, "b");
        assert!(a.store(5).unwrap());
        assert!(!b.store(5).unwrap());
        assert_eq!(b.others, [5]);
    }

    /// A state directory copied to another computer: its numbers are not
    /// used, and the first store there replaces them.
    #[test]
    fn another_computers_numbers_are_ignored() {
        let dir = Dir::new("copy");
        NodeNumbers::load(&dir.0, 5, "a").store(5).unwrap();
        let mut copy = NodeNumbers::load(&dir.0, 6, "a");
        assert_eq!(copy.own, None);
        assert!(copy.store(6).unwrap());
        assert_eq!(NodeNumbers::load(&dir.0, 6, "a").own, Some(6));
        assert_eq!(NodeNumbers::load(&dir.0, 5, "a").own, None);
    }

    /// A file that is there but can't be read is left alone.
    #[test]
    fn an_unreadable_file_is_not_replaced() {
        let dir = Dir::new("unreadable");
        std::fs::create_dir_all(&dir.0).unwrap();
        // Not UTF-8: fails to read for any user, but could be replaced.
        let text = b"machine = 5\nb = 7\n\xff = 8\n";
        std::fs::write(dir.0.join(FILE), text).unwrap();
        let mut n = NodeNumbers::load(&dir.0, 5, "a");
        assert_eq!(n.own, None);
        assert!(n.store(5).is_err());
        assert_eq!(n.own, None);
        assert_eq!(std::fs::read(dir.0.join(FILE)).unwrap(), text);
    }

    /// A process that holds the lock doesn't hold up the node.
    #[test]
    fn a_held_lock_is_not_waited_for_long() {
        let dir = Dir::new("lock");
        std::fs::create_dir_all(&dir.0).unwrap();
        let held = std::fs::File::create(dir.0.join(format!("{FILE}.lock"))).unwrap();
        held.lock().unwrap();
        let mut n = NodeNumbers::load(&dir.0, 5, "a");
        assert!(n.store(5).is_err());
        drop(held);
        assert!(n.store(5).unwrap());
    }

    #[test]
    fn garbage_is_ignored() {
        let dir = Dir::new("bad");
        std::fs::create_dir_all(&dir.0).unwrap();
        for text in ["", "x", "machine = 5", "machine = 5\na = x\na = 2097151\nb"] {
            std::fs::write(dir.0.join(FILE), text).unwrap();
            let n = NodeNumbers::load(&dir.0, 5, "a");
            assert_eq!((n.own, n.others.len()), (None, 0), "{text:?}");
        }
    }
}
