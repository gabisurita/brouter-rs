//! Rust implementation corresponding to:
//! - Java class: `btools.codec.TagValueCoder`
//! - Java source: `https://github.com/abrensch/brouter/blob/master/brouter-codec/src/main/java/btools/codec/TagValueCoder.java`
//! - Java class: `btools.codec.TagValueWrapper`
//! - Java source: `https://github.com/abrensch/brouter/blob/master/brouter-codec/src/main/java/btools/codec/TagValueWrapper.java`
//!
//! # Summary
//! Huffman tree decoder for tag value sets on nodes and links in RD5 files.

use super::bit_coder::{BitCoderContext, StatCoderContext};

/// TagValueWrapper contains the compact byte-encoded tag sequence and access permission.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TagValueWrapper {
    pub data: Vec<u8>,
    pub access_type: i32,
}

/// Optional validator for filtering tags and checking access rights during decode.
///
/// Corresponds to Java class `btools.codec.TagValueValidator`.
pub trait TagValueValidator: Sync {
    fn is_lookup_idx_used(&self, idx: i32) -> bool;
    fn access_type(&self, data: &[u8]) -> i32;
}

/// Flat node in the Huffman prefix tree stored inside [`TagValueCoder`].
pub enum HuffmanNode {
    Branch { child1: u32, child2: u32 },
    Leaf(Option<TagValueWrapper>),
}

/// TagValueCoder decodes tag descriptions using a flat Huffman prefix tree.
///
/// Corresponds to Java class `btools.codec.TagValueCoder`.
/// MicroCache cells encode a prefix tree header defining a dictionary of tag bitmasks.
pub struct TagValueCoder {
    pub nodes: Vec<HuffmanNode>,
}

const MAX_HUFFMAN_DEPTH: usize = 64;
const MAX_HUFFMAN_NODES: usize = 65_536;
const MAX_TAG_BUF_LEN: usize = 4096;

struct DecodeScratch {
    entries: Vec<(i32, i32)>,
    encode_buf: Vec<u8>,
}

impl TagValueCoder {
    /// Decodes the Huffman dictionary from the bitstream.
    pub fn new(bc: &mut StatCoderContext, validator: Option<&dyn TagValueValidator>) -> Self {
        Self::try_new(bc, validator).unwrap_or(Self {
            nodes: vec![HuffmanNode::Leaf(None)],
        })
    }

    /// Decodes the Huffman dictionary from the bitstream, returning an error on truncated or malformed inputs.
    pub fn try_new(
        bc: &mut StatCoderContext,
        validator: Option<&dyn TagValueValidator>,
    ) -> std::io::Result<Self> {
        let mut nodes = Vec::with_capacity(32);
        let mut scratch = DecodeScratch {
            entries: Vec::with_capacity(16),
            encode_buf: vec![0u8; 256],
        };
        Self::decode_tree_into(&mut bc.bit_coder, validator, 0, &mut nodes, &mut scratch)?;
        Ok(Self { nodes })
    }

    fn decode_tree_into(
        bc: &mut BitCoderContext,
        validator: Option<&dyn TagValueValidator>,
        depth: usize,
        nodes: &mut Vec<HuffmanNode>,
        scratch: &mut DecodeScratch,
    ) -> std::io::Result<u32> {
        if depth > MAX_HUFFMAN_DEPTH || nodes.len() >= MAX_HUFFMAN_NODES || bc.is_past_eof() {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "Malformed or truncated Huffman tag tree",
            ));
        }
        let is_node = bc.decode_bit();
        if bc.is_past_eof() {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "Truncated Huffman tag tree",
            ));
        }
        let idx = nodes.len() as u32;
        nodes.push(HuffmanNode::Leaf(None));
        if is_node {
            let child1 = Self::decode_tree_into(bc, validator, depth + 1, nodes, scratch)?;
            let child2 = Self::decode_tree_into(bc, validator, depth + 1, nodes, scratch)?;
            nodes[idx as usize] = HuffmanNode::Branch { child1, child2 };
            return Ok(idx);
        }

        let mut inum = 0i32;
        let mut last_encoded_inum = 0i32;
        scratch.entries.clear();

        loop {
            let delta = bc.decode_var_bits();
            if bc.is_past_eof() || delta < 0 {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "Malformed tag index delta in Huffman leaf",
                ));
            }
            if scratch.entries.is_empty() && delta == 0 {
                return Ok(idx);
            }
            if delta == 0 {
                break;
            }
            inum = inum.saturating_add(delta);

            let data = bc.decode_var_bits();
            if bc.is_past_eof() || data < 0 {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "Malformed tag value in Huffman leaf",
                ));
            }

            let used = match validator {
                Some(v) => v.is_lookup_idx_used(inum),
                None => true,
            };

            if used {
                scratch.entries.push((inum - last_encoded_inum, data));
                last_encoded_inum = inum;
                if scratch.entries.len() > MAX_TAG_BUF_LEN {
                    return Err(std::io::Error::new(
                        std::io::ErrorKind::InvalidData,
                        "Huffman leaf tag set exceeds maximum length",
                    ));
                }
            }
        }

        let needed_cap = (scratch.entries.len() * 6 + 16).clamp(64, MAX_TAG_BUF_LEN);
        if scratch.encode_buf.len() < needed_cap {
            scratch.encode_buf.resize(needed_cap, 0);
        }
        let encoded_len = loop {
            let len = {
                let mut ctx = BitCoderContext::new(&mut scratch.encode_buf);
                for &(delta_inum, data) in &scratch.entries {
                    ctx.encode_var_bits(delta_inum);
                    ctx.encode_var_bits(data);
                }
                ctx.encode_var_bits(0);
                ctx.close_and_get_encoded_length()
            };
            if len <= scratch.encode_buf.len() {
                break len;
            }
            if scratch.encode_buf.len() >= MAX_TAG_BUF_LEN {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "Encoded Huffman tag set exceeds maximum buffer size",
                ));
            }
            scratch.encode_buf.resize(MAX_TAG_BUF_LEN, 0);
        };

        let encoded_slice = &scratch.encode_buf[..encoded_len];
        let access_type = match validator {
            Some(v) => v.access_type(encoded_slice),
            None => 2,
        };

        if access_type > 0 {
            nodes[idx as usize] = HuffmanNode::Leaf(Some(TagValueWrapper {
                data: encoded_slice.to_vec(),
                access_type,
            }));
        }
        Ok(idx)
    }

    /// Decodes the next tag value set from the bitstream as a borrowed reference into the tree.
    #[inline]
    pub fn decode_tag_value_set_ref(&self, bc: &mut StatCoderContext) -> Option<&TagValueWrapper> {
        let mut idx = 0usize;
        while let Some(node) = self.nodes.get(idx) {
            match node {
                HuffmanNode::Branch { child1, child2 } => {
                    let bit = bc.decode_bit();
                    idx = if bit { *child2 } else { *child1 } as usize;
                }
                HuffmanNode::Leaf(wrapper) => return wrapper.as_ref(),
            }
        }
        None
    }

    /// Decodes the next tag value set from the bitstream using the Huffman tree.
    #[inline]
    pub fn decode_tag_value_set(&self, bc: &mut StatCoderContext) -> Option<TagValueWrapper> {
        self.decode_tag_value_set_ref(bc).cloned()
    }
}
