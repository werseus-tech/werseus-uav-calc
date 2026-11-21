// SPDX-License-Identifier: AGPL-3.0-or-later
//! Serileştirilebilir bir değerin ucuz 64 bit parmak izi.
//!
//! JSON'a çevirmeden, serde'nin gördüğü değerleri doğrudan bir karma fonksiyonuna akıtan küçük
//! bir `serde::Serializer`. Sayıları metne biçimlendirmez, dizgileri kaçış karakterleriyle
//! yeniden yazmaz, bellek ayırmaz; bu yüzden kare başı "değer değişti mi?" sorusu için JSON
//! serileştirmesinden çok daha ucuzdur.
//!
//! Eşitlik anlamı `serde_json` ile aynı tutulur: aynı JSON'u üreten iki değer aynı parmak izini
//! verir (serde öznitelikleri, ör. `skip_serializing_if`, iki yolda da aynı alanları atlar).
//! JSON'un sonlu olmayan sayıları (`NaN`, `inf`) `null` yazması gibi, burada da bunlar `None` ile
//! aynı işareti alır. Farklı JSON üreten değerler ise (64 bitlik karma çakışması dışında) farklı
//! parmak izi verir: her değerin önüne tür işareti, dizgilerin ve dizilerin önüne uzunluk eklenir.
use serde::ser::{self, Serialize};
use std::hash::Hasher;

/// `value`'nun parmak izi. Serileştirme hata verirse (ör. dizgi olmayan harita anahtarı
/// `serde_json`'da da hata olurdu) `0` döner.
pub fn fingerprint<T: Serialize + ?Sized>(value: &T) -> u64 {
    let mut h = HashSer(WordHasher::default());
    match value.serialize(&mut h) {
        Ok(()) => h.0.finish(),
        Err(_) => 0,
    }
}

/// Sözcük (8 bayt) adımlı hızlı karma: `h = (rotl(h, 5) ^ w) * K`. Saldırıya dayanıklı değildir
/// (gerekmez; yalnız değişiklik algılama), ama her adım `h` üzerinde bire bir olduğu için tek bir
/// sözcüğü değişen girdi her zaman farklı sonuç verir. Uzun dizgilerde (kayıtlı varyantların
/// JSON metni) SipHash'ten birkaç kat hızlıdır.
#[derive(Default)]
struct WordHasher(u64);

const K: u64 = 0x517c_c1b7_2722_0a95;

impl WordHasher {
    #[inline]
    fn add(&mut self, w: u64) {
        self.0 = (self.0.rotate_left(5) ^ w).wrapping_mul(K);
    }
}

impl Hasher for WordHasher {
    fn write(&mut self, bytes: &[u8]) {
        let mut chunks = bytes.chunks_exact(8);
        for c in &mut chunks {
            let mut w = [0u8; 8];
            w.copy_from_slice(c);
            self.add(u64::from_le_bytes(w));
        }
        let rest = chunks.remainder();
        if !rest.is_empty() {
            let mut w = [0u8; 8];
            w[..rest.len()].copy_from_slice(rest);
            // The remainder length is mixed in so "a" padded with zero bytes and "a" differ.
            self.add(u64::from_le_bytes(w) ^ ((rest.len() as u64) << 59));
        }
    }
    fn write_u8(&mut self, i: u8) {
        self.add(u64::from(i));
    }
    fn write_u64(&mut self, i: u64) {
        self.add(i);
    }
    fn write_usize(&mut self, i: usize) {
        self.add(i as u64);
    }
    fn finish(&self) -> u64 {
        // Final avalanche (SplitMix64 finaliser) so nearby states spread over all bits.
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
}

#[derive(Debug)]
pub struct Error(String);

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

impl ser::Error for Error {
    fn custom<T: std::fmt::Display>(msg: T) -> Self {
        Error(msg.to_string())
    }
}

// Tür işaretleri: farklı yapıdaki değerlerin aynı bayt dizisini üretmemesi için.
const T_NULL: u8 = 0;
const T_BOOL: u8 = 1;
const T_INT: u8 = 2;
const T_UINT: u8 = 3;
const T_FLOAT: u8 = 4;
const T_STR: u8 = 5;
const T_BYTES: u8 = 6;
const T_SEQ: u8 = 7;
const T_MAP: u8 = 8;
const T_VARIANT: u8 = 9;
const T_END: u8 = 10;

pub struct HashSer<H: Hasher>(H);

impl<H: Hasher> HashSer<H> {
    fn tag(&mut self, t: u8) {
        self.0.write_u8(t);
    }

    fn str(&mut self, s: &str) {
        self.tag(T_STR);
        self.0.write_usize(s.len());
        self.0.write(s.as_bytes());
    }

    fn float(&mut self, v: f64) {
        if v.is_finite() {
            self.tag(T_FLOAT);
            self.0.write_u64(v.to_bits());
        } else {
            // serde_json writes NaN / inf as `null`.
            self.tag(T_NULL);
        }
    }
}

type R = Result<(), Error>;

impl<H: Hasher> ser::Serializer for &mut HashSer<H> {
    type Ok = ();
    type Error = Error;
    type SerializeSeq = Self;
    type SerializeTuple = Self;
    type SerializeTupleStruct = Self;
    type SerializeTupleVariant = Self;
    type SerializeMap = Self;
    type SerializeStruct = Self;
    type SerializeStructVariant = Self;

    fn serialize_bool(self, v: bool) -> R {
        self.tag(T_BOOL);
        self.0.write_u8(u8::from(v));
        Ok(())
    }
    fn serialize_i8(self, v: i8) -> R {
        self.serialize_i64(i64::from(v))
    }
    fn serialize_i16(self, v: i16) -> R {
        self.serialize_i64(i64::from(v))
    }
    fn serialize_i32(self, v: i32) -> R {
        self.serialize_i64(i64::from(v))
    }
    fn serialize_i64(self, v: i64) -> R {
        if v >= 0 {
            // `5_i64` and `5_u64` are the same JSON text.
            return self.serialize_u64(v as u64);
        }
        self.tag(T_INT);
        self.0.write_i64(v);
        Ok(())
    }
    fn serialize_i128(self, v: i128) -> R {
        match u64::try_from(v) {
            Ok(u) => self.serialize_u64(u),
            Err(_) => {
                self.tag(T_INT);
                self.0.write_i128(v);
                Ok(())
            }
        }
    }
    fn serialize_u8(self, v: u8) -> R {
        self.serialize_u64(u64::from(v))
    }
    fn serialize_u16(self, v: u16) -> R {
        self.serialize_u64(u64::from(v))
    }
    fn serialize_u32(self, v: u32) -> R {
        self.serialize_u64(u64::from(v))
    }
    fn serialize_u64(self, v: u64) -> R {
        self.tag(T_UINT);
        self.0.write_u64(v);
        Ok(())
    }
    fn serialize_u128(self, v: u128) -> R {
        match u64::try_from(v) {
            Ok(u) => self.serialize_u64(u),
            Err(_) => {
                self.tag(T_UINT);
                self.0.write_u128(v);
                Ok(())
            }
        }
    }
    fn serialize_f32(self, v: f32) -> R {
        self.float(f64::from(v));
        Ok(())
    }
    fn serialize_f64(self, v: f64) -> R {
        self.float(v);
        Ok(())
    }
    fn serialize_char(self, v: char) -> R {
        let mut b = [0u8; 4];
        self.str(v.encode_utf8(&mut b));
        Ok(())
    }
    fn serialize_str(self, v: &str) -> R {
        self.str(v);
        Ok(())
    }
    fn serialize_bytes(self, v: &[u8]) -> R {
        self.tag(T_BYTES);
        self.0.write_usize(v.len());
        self.0.write(v);
        Ok(())
    }
    fn serialize_none(self) -> R {
        self.tag(T_NULL);
        Ok(())
    }
    fn serialize_some<T: Serialize + ?Sized>(self, value: &T) -> R {
        value.serialize(self)
    }
    fn serialize_unit(self) -> R {
        self.tag(T_NULL);
        Ok(())
    }
    fn serialize_unit_struct(self, _name: &'static str) -> R {
        self.tag(T_NULL);
        Ok(())
    }
    fn serialize_unit_variant(self, _name: &'static str, _idx: u32, variant: &'static str) -> R {
        // JSON: the variant name as a string.
        self.str(variant);
        Ok(())
    }
    fn serialize_newtype_struct<T: Serialize + ?Sized>(self, _name: &'static str, value: &T) -> R {
        value.serialize(self)
    }
    fn serialize_newtype_variant<T: Serialize + ?Sized>(
        self,
        _name: &'static str,
        _idx: u32,
        variant: &'static str,
        value: &T,
    ) -> R {
        self.tag(T_VARIANT);
        self.str(variant);
        value.serialize(self)
    }
    fn serialize_seq(self, _len: Option<usize>) -> Result<Self, Error> {
        self.tag(T_SEQ);
        Ok(self)
    }
    fn serialize_tuple(self, _len: usize) -> Result<Self, Error> {
        self.tag(T_SEQ);
        Ok(self)
    }
    fn serialize_tuple_struct(self, _name: &'static str, _len: usize) -> Result<Self, Error> {
        self.tag(T_SEQ);
        Ok(self)
    }
    fn serialize_tuple_variant(
        self,
        _name: &'static str,
        _idx: u32,
        variant: &'static str,
        _len: usize,
    ) -> Result<Self, Error> {
        self.tag(T_VARIANT);
        self.str(variant);
        self.tag(T_SEQ);
        Ok(self)
    }
    fn serialize_map(self, _len: Option<usize>) -> Result<Self, Error> {
        self.tag(T_MAP);
        Ok(self)
    }
    fn serialize_struct(self, _name: &'static str, _len: usize) -> Result<Self, Error> {
        self.tag(T_MAP);
        Ok(self)
    }
    fn serialize_struct_variant(
        self,
        _name: &'static str,
        _idx: u32,
        variant: &'static str,
        _len: usize,
    ) -> Result<Self, Error> {
        self.tag(T_VARIANT);
        self.str(variant);
        self.tag(T_MAP);
        Ok(self)
    }
}

/// Sıra elemanları; bitişte uzunluk yerine bitiş işareti (elemanların kendileri tür işaretli
/// olduğu için `[a, b]` ile `[ab]` ayrışır).
macro_rules! seq_like {
    ($tr:ident, $method:ident) => {
        impl<H: Hasher> ser::$tr for &mut HashSer<H> {
            type Ok = ();
            type Error = Error;
            fn $method<T: Serialize + ?Sized>(&mut self, value: &T) -> R {
                value.serialize(&mut **self)
            }
            fn end(self) -> R {
                self.tag(T_END);
                Ok(())
            }
        }
    };
}
seq_like!(SerializeSeq, serialize_element);
seq_like!(SerializeTuple, serialize_element);
seq_like!(SerializeTupleStruct, serialize_field);
seq_like!(SerializeTupleVariant, serialize_field);

impl<H: Hasher> ser::SerializeMap for &mut HashSer<H> {
    type Ok = ();
    type Error = Error;
    fn serialize_key<T: Serialize + ?Sized>(&mut self, key: &T) -> R {
        key.serialize(&mut **self)
    }
    fn serialize_value<T: Serialize + ?Sized>(&mut self, value: &T) -> R {
        value.serialize(&mut **self)
    }
    fn end(self) -> R {
        self.tag(T_END);
        Ok(())
    }
}

macro_rules! struct_like {
    ($tr:ident) => {
        impl<H: Hasher> ser::$tr for &mut HashSer<H> {
            type Ok = ();
            type Error = Error;
            fn serialize_field<T: Serialize + ?Sized>(
                &mut self,
                key: &'static str,
                value: &T,
            ) -> R {
                self.str(key);
                value.serialize(&mut **self)
            }
            fn end(self) -> R {
                self.tag(T_END);
                Ok(())
            }
        }
    };
}
struct_like!(SerializeStruct);
struct_like!(SerializeStructVariant);

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    #[derive(serde::Serialize, Clone)]
    struct Inner {
        a: f64,
        #[serde(skip_serializing_if = "Option::is_none")]
        o: Option<u32>,
        tags: Vec<String>,
    }

    #[derive(serde::Serialize, Clone)]
    enum E {
        Unit,
        New(f64),
        Tuple(i32, i32),
        Named { x: f64 },
    }

    #[derive(serde::Serialize, Clone)]
    struct Outer {
        name: String,
        inner: Inner,
        list: Vec<E>,
        map: BTreeMap<String, f64>,
        t: (u8, bool),
    }

    fn sample() -> Outer {
        Outer {
            name: "x".into(),
            inner: Inner {
                a: 1.5,
                o: None,
                tags: vec!["ab".into(), "c".into()],
            },
            list: vec![E::Unit, E::New(2.0), E::Tuple(-1, 3), E::Named { x: 0.0 }],
            map: [("k".to_string(), 1.0)].into_iter().collect(),
            t: (7, true),
        }
    }

    /// Fingerprints are equal exactly when the JSON texts are equal, over a set of variants
    /// that each change one thing (including near-miss strings and -0.0).
    #[test]
    fn word_hasher_sees_every_byte() {
        let h = |b: &[u8]| {
            let mut w = WordHasher::default();
            w.write(b);
            w.finish()
        };
        let base: Vec<u8> = (0..37u8).collect();
        let mut seen = std::collections::HashSet::new();
        assert!(seen.insert(h(&base)));
        for i in 0..base.len() {
            let mut b = base.clone();
            b[i] ^= 1;
            assert!(seen.insert(h(&b)), "flip at {i}");
        }
        // Trailing zero bytes and truncation change the result too.
        assert!(seen.insert(h(&base[..36])));
        let mut longer = base.clone();
        longer.push(0);
        assert!(seen.insert(h(&longer)));
    }

    #[test]
    fn agrees_with_json_equality() {
        let base = sample();
        let mut variants: Vec<Outer> = vec![base.clone()];
        let edits: Vec<fn(&mut Outer)> = vec![
            |o| o.name = "y".into(),
            |o| o.inner.a = 1.5000000001,
            |o| o.inner.o = Some(0),
            |o| o.inner.tags = vec!["a".into(), "bc".into()],
            |o| o.inner.tags = vec!["abc".into()],
            |o| o.inner.tags.clear(),
            |o| o.list[0] = E::New(0.0),
            |o| o.list[1] = E::New(-2.0),
            |o| o.list[2] = E::Tuple(-1, 4),
            |o| o.list[3] = E::Named { x: -0.0 },
            |o| {
                o.list.pop();
            },
            |o| {
                o.map.insert("j".into(), 1.0);
            },
            |o| o.t.0 = 8,
            |o| o.t.1 = false,
            |o| o.inner.a = f64::NAN,
            |o| o.inner.a = f64::INFINITY,
        ];
        for e in &edits {
            let mut v = base.clone();
            e(&mut v);
            variants.push(v);
        }
        for a in &variants {
            for b in &variants {
                let ja = serde_json::to_string(a).unwrap();
                let jb = serde_json::to_string(b).unwrap();
                assert_eq!(ja == jb, fingerprint(a) == fingerprint(b), "{ja} vs {jb}");
            }
        }
        // Repeated runs are stable.
        assert_eq!(fingerprint(&base), fingerprint(&sample()));
    }
}
