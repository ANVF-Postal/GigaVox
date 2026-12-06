//! Versioned persistence for terrain edits over a deterministic base world.
use crate::{
    residency::{record_edit, EditJournal, HEIGHT_CELLS, TILE_CELLS},
    terrain::{GENERATOR_VERSION, SEED},
    SUBUNITS,
};
use std::{
    fs::{self, File, OpenOptions},
    io::{self, BufWriter, Read, Write},
    path::Path,
    time::{SystemTime, UNIX_EPOCH},
};

const MAX_BYTES: usize = 4 * 1024 * 1024;
const MAX_COORDINATE: i64 = 65_536 * SUBUNITS;

fn header() -> String {
    format!("GIGAVOX-TERRAIN 1 {GENERATOR_VERSION} {SEED} {SUBUNITS}")
}

fn invalid(message: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}

pub fn load(path: &Path) -> io::Result<EditJournal> {
    let file = match File::open(path) {
        Ok(file) => file,
        Err(error) if error.kind() == io::ErrorKind::NotFound => return Ok(EditJournal::new()),
        Err(error) => return Err(error),
    };
    let mut data = String::new();
    file.take((MAX_BYTES + 1) as u64)
        .read_to_string(&mut data)?;
    if data.len() > MAX_BYTES || !data.ends_with('\n') {
        return Err(invalid(
            "terrain save exceeds the size limit or is truncated",
        ));
    }
    let mut lines = data.lines();
    if lines.next() != Some(header().as_str()) || lines.next_back() != Some("END") {
        return Err(invalid(
            "terrain save has an incompatible version or missing end marker",
        ));
    }
    let mut journal = EditJournal::new();
    for line in lines {
        let values = line
            .split_ascii_whitespace()
            .map(str::parse::<i64>)
            .collect::<Result<Vec<_>, _>>()
            .map_err(|_| invalid("invalid terrain edit number"))?;
        let [x0, y0, z0, x1, y1, z1, material] = values[..] else {
            return Err(invalid("invalid terrain edit field count"));
        };
        let lo = [x0, y0, z0];
        let hi = [x1, y1, z1];
        if (0..3).any(|i| lo[i] >= hi[i])
            || [x0, z0, x1, z1]
                .into_iter()
                .any(|v| !(-MAX_COORDINATE..=MAX_COORDINATE).contains(&v))
            || y0 < 0
            || y1 > HEIGHT_CELLS
            || ![0, 2]
                .into_iter()
                .all(|i| lo[i].div_euclid(TILE_CELLS) == (hi[i] - 1).div_euclid(TILE_CELLS))
            || !(0..=5).contains(&material)
        {
            return Err(invalid(
                "terrain edit outside supported bounds or materials",
            ));
        }
        record_edit(&mut journal, lo, hi, material as u16);
    }
    Ok(journal)
}

pub fn store(path: &Path, journal: &EditJournal) -> io::Result<()> {
    let mut keys: Vec<_> = journal.keys().copied().collect();
    keys.sort_unstable();
    let mut data = format!("{}\n", header());
    for key in keys {
        for &([x0, y0, z0], [x1, y1, z1], material) in &journal[&key] {
            use std::fmt::Write as _;
            writeln!(data, "{x0} {y0} {z0} {x1} {y1} {z1} {material}").expect("write to string");
            if data.len() > MAX_BYTES - 4 {
                return Err(invalid("terrain edit save exceeds 4 MiB"));
            }
        }
    }
    data.push_str("END\n");

    let nonce = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let temp = path.with_extension(format!("tmp-{}-{nonce}", std::process::id()));
    let mut file = BufWriter::new(
        OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&temp)?,
    );
    let result = (|| {
        file.write_all(data.as_bytes())?;
        file.flush()?;
        file.get_ref().sync_all()?;
        drop(file);
        fs::rename(&temp, path)?;
        #[cfg(unix)]
        File::open(
            path.parent()
                .filter(|p| !p.as_os_str().is_empty())
                .unwrap_or(Path::new(".")),
        )?
        .sync_all()?;
        Ok(())
    })();
    if result.is_err() {
        let _ = fs::remove_file(temp);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{residency::replay_region, World};

    #[test]
    fn restores_ordered_cross_tile_placement_and_carving() {
        let path = std::env::temp_dir().join(format!("gigavox-save-test-{}", std::process::id()));
        let mut journal = EditJournal::new();
        record_edit(&mut journal, [-1, 9, -1], [1, 10, 1], 5);
        store(&path, &journal).unwrap();
        record_edit(&mut journal, [-1, 9, -1], [0, 10, 0], 0);
        store(&path, &journal).unwrap();
        let loaded = load(&path).unwrap();
        assert_eq!(loaded, journal);
        let mut world = World::default();
        for tile in loaded.keys() {
            replay_region(&mut world, &loaded, *tile);
        }
        assert_eq!(world.get([-1, 9, -1]), 0);
        assert_eq!(world.get([0, 9, 0]), 5);
        fs::write(&path, format!("{}\n0 0 0 1 1 1 3\n", header())).unwrap();
        assert_eq!(load(&path).unwrap_err().kind(), io::ErrorKind::InvalidData);
        fs::remove_file(path).unwrap();
    }
}
