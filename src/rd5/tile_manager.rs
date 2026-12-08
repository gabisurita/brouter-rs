//! Rust implementation corresponding to:
//! - Java class: `btools.mapaccess.NodesCache`
//! - Java source: `https://github.com/abrensch/brouter/blob/master/brouter-mapaccess/src/main/java/btools/mapaccess/NodesCache.java`
//! - Java class: `btools.mapaccess.StorageConfigHelper`
//! - Java source: `https://github.com/abrensch/brouter/blob/master/brouter-mapaccess/src/main/java/btools/mapaccess/StorageConfigHelper.java`
//!
//! # Summary
//! Manages open `.rd5` physical files in a segment directory, computes tile coordinates,
//! and loads/decodes 1°×1° squares and MicroCache cells with LRU square and route caching.

use std::collections::{HashMap, VecDeque};
use std::fs::File;
use std::io::{self, Error, ErrorKind, Read, Seek, SeekFrom};
use std::ops::RangeInclusive;
use std::path::{Path, PathBuf};
use std::sync::Arc;

#[cfg(feature = "rayon")]
use rayon::prelude::*;

use super::codec::tag_coder::TagValueValidator;
use super::micro_cache::DecodedMicroCache;
use super::osm_file::OsmFile;
use super::physical_file::PhysicalFile;
use crate::types::BoundingBox;

/// Result of decoding all MicroCache sub-cells overlapping a [`BoundingBox`].
pub struct DecodedBbox {
    pub cells: Vec<DecodedMicroCache>,
    pub elevation_types: Vec<((i32, i32), u8)>,
}

struct RawRowChunk {
    bytes: Vec<u8>,
    cells: Vec<(usize, usize, i32, i32)>,
    divisor: i32,
}

pub const DEFAULT_MAX_CACHED_SQUARES: usize = 64;

pub struct TileManager {
    pub segment_dir: PathBuf,
    pub files: HashMap<String, PhysicalFile>,
    pub max_cached_squares: usize,
    pub square_cache: HashMap<(i32, i32), Arc<Vec<DecodedMicroCache>>>,
    pub lru_order: VecDeque<(i32, i32)>,
}

impl TileManager {
    pub fn new<P: AsRef<Path>>(segment_dir: P) -> Self {
        Self::with_cache_capacity(segment_dir, DEFAULT_MAX_CACHED_SQUARES)
    }

    pub fn with_cache_capacity<P: AsRef<Path>>(segment_dir: P, max_cached_squares: usize) -> Self {
        Self {
            segment_dir: segment_dir.as_ref().to_path_buf(),
            files: HashMap::new(),
            max_cached_squares,
            square_cache: HashMap::new(),
            lru_order: VecDeque::new(),
        }
    }

    /// Returns the number of 1°×1° squares currently held in the LRU cache.
    pub fn cached_square_count(&self) -> usize {
        self.square_cache.len()
    }

    /// Clears the decoded 1°×1° square cache.
    pub fn clear_cache(&mut self) {
        self.square_cache.clear();
        self.lru_order.clear();
    }

    /// Computes the 5°×5° filename base (e.g., "W5_N50") from microdegree coordinates.
    pub fn get_segment_filename_base(ilon: i32, ilat: i32) -> String {
        let lon_degree = ilon / 1_000_000;
        let lat_degree = ilat / 1_000_000;

        let lon_mod5 = lon_degree % 5;
        let lat_mod5 = lat_degree % 5;

        let lon = lon_degree - 180 - lon_mod5;
        let lat = lat_degree - 90 - lat_mod5;

        let slon = if lon < 0 {
            format!("W{}", -lon)
        } else {
            format!("E{}", lon)
        };
        let slat = if lat < 0 {
            format!("S{}", -lat)
        } else {
            format!("N{}", lat)
        };

        format!("{}_{}", slon, slat)
    }

    /// Opens or retrieves an existing PhysicalFile for the given tile name (e.g., "W5_N50").
    pub fn get_physical_file(&mut self, filename_base: &str) -> io::Result<&mut PhysicalFile> {
        use std::collections::hash_map::Entry;
        match self.files.entry(filename_base.to_string()) {
            Entry::Occupied(entry) => Ok(entry.into_mut()),
            Entry::Vacant(entry) => {
                let path = self.segment_dir.join(format!("{}.rd5", filename_base));
                if !path.exists() {
                    return Err(Error::new(
                        ErrorKind::NotFound,
                        format!("RD5 segment file not found: {:?}", path),
                    ));
                }
                let pf = PhysicalFile::open(&path)?;
                Ok(entry.insert(pf))
            }
        }
    }

    /// Returns the elevation type (1 = 1-arcsec, 3 = 3-arcsec) for the given 1°×1° square.
    pub fn get_elevation_type(&mut self, lon_degree: i32, lat_degree: i32) -> u8 {
        let ilon = lon_degree * 1_000_000;
        let ilat = lat_degree * 1_000_000;
        let filename_base = Self::get_segment_filename_base(ilon, ilat);
        if let Ok(pf) = self.get_physical_file(&filename_base) {
            pf.elevation_type
        } else {
            3
        }
    }

    /// Loads the `OsmFile` for a specific 1°×1° square.
    pub fn load_osm_file(
        &mut self,
        lon_degree: i32,
        lat_degree: i32,
    ) -> io::Result<(OsmFile, File)> {
        let ilon = lon_degree * 1_000_000;
        let ilat = lat_degree * 1_000_000;
        let filename_base = Self::get_segment_filename_base(ilon, ilat);
        let pf = self.get_physical_file(&filename_base)?;

        let osmf = OsmFile::new(pf, lon_degree, lat_degree)?;
        let file_clone = pf.file.try_clone()?;
        Ok((osmf, file_clone))
    }

    /// Retrieves a decoded 1°×1° square from the LRU cache, or decodes it from disk on miss.
    pub fn decode_square_cached(
        &mut self,
        lon_degree: i32,
        lat_degree: i32,
    ) -> io::Result<Arc<Vec<DecodedMicroCache>>> {
        let key = (lon_degree, lat_degree);
        if let Some(cached) = self.square_cache.get(&key).cloned() {
            if let Some(pos) = self.lru_order.iter().position(|&k| k == key) {
                self.lru_order.remove(pos);
            }
            self.lru_order.push_back(key);
            return Ok(cached);
        }

        let decoded = Arc::new(self.decode_all_in_square(lon_degree, lat_degree, None)?);
        if self.max_cached_squares > 0 {
            while self.square_cache.len() >= self.max_cached_squares {
                if let Some(oldest) = self.lru_order.pop_front() {
                    self.square_cache.remove(&oldest);
                } else {
                    break;
                }
            }
            self.square_cache.insert(key, Arc::clone(&decoded));
            self.lru_order.push_back(key);
        }
        Ok(decoded)
    }

    fn read_square_rows(
        osmf: &OsmFile,
        file: &mut File,
        rel_lon_range: RangeInclusive<i32>,
        rel_lat_range: RangeInclusive<i32>,
        out_chunks: &mut Vec<RawRowChunk>,
    ) -> io::Result<()> {
        let divisor = osmf.divisor;
        let lon_start = *rel_lon_range.start();
        let lon_end = *rel_lon_range.end();
        if lon_start > lon_end || rel_lat_range.is_empty() {
            return Ok(());
        }

        for rel_lat in rel_lat_range {
            let first_sub = (rel_lat * divisor + lon_start) as usize;
            let last_sub = (rel_lat * divisor + lon_end) as usize;
            let row_start = osmf.get_cell_offsets(first_sub).0;
            let row_end = osmf.get_cell_offsets(last_sub).1;
            if row_end <= row_start {
                continue;
            }

            let mut row_buf = vec![0u8; (row_end - row_start) as usize];
            file.seek(SeekFrom::Start(row_start))?;
            file.read_exact(&mut row_buf)?;

            let mut cells = Vec::with_capacity((lon_end - lon_start + 1) as usize);
            let lat_idx = divisor * osmf.lat_degree + rel_lat;
            for rel_lon in lon_start..=lon_end {
                let sub_idx = (rel_lat * divisor + rel_lon) as usize;
                let (c_start, c_end) = osmf.get_cell_offsets(sub_idx);
                if c_end > c_start {
                    let lon_idx = divisor * osmf.lon_degree + rel_lon;
                    cells.push((
                        (c_start - row_start) as usize,
                        (c_end - row_start) as usize,
                        lon_idx,
                        lat_idx,
                    ));
                }
            }
            if !cells.is_empty() {
                out_chunks.push(RawRowChunk {
                    bytes: row_buf,
                    cells,
                    divisor,
                });
            }
        }
        Ok(())
    }

    fn decode_row_chunks(
        chunks: Vec<RawRowChunk>,
        way_validator: Option<&dyn TagValueValidator>,
    ) -> io::Result<Vec<DecodedMicroCache>> {
        let decode_chunk = |mut chunk: RawRowChunk| -> io::Result<Vec<DecodedMicroCache>> {
            let mut decoded = Vec::with_capacity(chunk.cells.len());
            for (start, end, lon_idx, lat_idx) in chunk.cells {
                let mc = DecodedMicroCache::decode_slice(
                    &mut chunk.bytes[start..end],
                    lon_idx,
                    lat_idx,
                    chunk.divisor,
                    way_validator,
                )?;
                if !mc.nodes.is_empty() {
                    decoded.push(mc);
                }
            }
            Ok(decoded)
        };

        #[cfg(feature = "rayon")]
        let nested: io::Result<Vec<Vec<DecodedMicroCache>>> =
            chunks.into_par_iter().map(decode_chunk).collect();

        #[cfg(not(feature = "rayon"))]
        let nested: io::Result<Vec<Vec<DecodedMicroCache>>> =
            chunks.into_iter().map(decode_chunk).collect();

        let nested = nested?;
        let total: usize = nested.iter().map(Vec::len).sum();
        let mut flat = Vec::with_capacity(total);
        for mut v in nested {
            flat.append(&mut v);
        }
        Ok(flat)
    }

    /// Decodes all microcaches in a 1°×1° square.
    pub fn decode_all_in_square(
        &mut self,
        lon_degree: i32,
        lat_degree: i32,
        way_validator: Option<&dyn TagValueValidator>,
    ) -> io::Result<Vec<DecodedMicroCache>> {
        let (osmf, mut file) = self.load_osm_file(lon_degree, lat_degree)?;
        if !osmf.has_data {
            return Ok(Vec::new());
        }

        let divisor = osmf.divisor;
        let mut chunks = Vec::with_capacity(divisor as usize);
        Self::read_square_rows(
            &osmf,
            &mut file,
            0..=divisor - 1,
            0..=divisor - 1,
            &mut chunks,
        )?;
        Self::decode_row_chunks(chunks, way_validator)
    }

    /// Decodes only the MicroCache sub-cells overlapping `bbox` across all touched 1°×1° squares,
    /// reading contiguous rows from disk and decoding across all squares in parallel.
    ///
    /// Missing `.rd5` squares are skipped.
    pub fn decode_bounding_box(
        &mut self,
        bbox: BoundingBox,
        way_validator: Option<&dyn TagValueValidator>,
    ) -> io::Result<DecodedBbox> {
        let min_ilon = ((bbox.min_lon + 180.0) * 1_000_000.0).floor() as i32;
        let max_ilon = ((bbox.max_lon + 180.0) * 1_000_000.0).ceil() as i32;
        let min_ilat = ((bbox.min_lat + 90.0) * 1_000_000.0).floor() as i32;
        let max_ilat = ((bbox.max_lat + 90.0) * 1_000_000.0).ceil() as i32;

        let rel_range = |lo: i32, hi: i32, origin: i32, cellsize: i32, divisor: i32| {
            if hi < origin || lo >= origin + 1_000_000 {
                return None;
            }
            let r0 = ((lo - origin).max(0) / cellsize).clamp(0, divisor - 1);
            let r1 = ((hi - origin).min(999_999) / cellsize).clamp(0, divisor - 1);
            Some(r0..=r1)
        };

        let mut elevation_types = Vec::new();
        let mut raw_chunks = Vec::new();

        for lon_deg in min_ilon.div_euclid(1_000_000)..=max_ilon.div_euclid(1_000_000) {
            for lat_deg in min_ilat.div_euclid(1_000_000)..=max_ilat.div_euclid(1_000_000) {
                elevation_types.push((
                    (lon_deg, lat_deg),
                    self.get_elevation_type(lon_deg, lat_deg),
                ));
                let Ok((osmf, mut file)) = self.load_osm_file(lon_deg, lat_deg) else {
                    continue;
                };
                if !osmf.has_data {
                    continue;
                }
                let (Some(lon_r), Some(lat_r)) = (
                    rel_range(
                        min_ilon,
                        max_ilon,
                        lon_deg * 1_000_000,
                        osmf.cellsize,
                        osmf.divisor,
                    ),
                    rel_range(
                        min_ilat,
                        max_ilat,
                        lat_deg * 1_000_000,
                        osmf.cellsize,
                        osmf.divisor,
                    ),
                ) else {
                    continue;
                };
                Self::read_square_rows(&osmf, &mut file, lon_r, lat_r, &mut raw_chunks)?;
            }
        }

        Ok(DecodedBbox {
            cells: Self::decode_row_chunks(raw_chunks, way_validator)?,
            elevation_types,
        })
    }
}
