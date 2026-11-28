//! The `digitel` ion-pump record (`digitelRecord.c` / `digitelRecord.dbd`).

use std::any::Any;

use epics_rs::base::error::{CaError, CaResult};
use epics_rs::base::server::recgbl::{EventMask, alarm_status};
use epics_rs::base::server::record::{
    AlarmSeverity, CommonFields, FieldDesc, FieldIx, FieldMetadataOverride, Monitor,
    ProcessOutcome, Record, declared_set,
};
use epics_rs::base::types::{EpicsValue, PvString};

use super::dbd_generated::DIGITEL_FIELDS;
use super::{rec_gbl_alarm, rec_gbl_range, record_fields, set_sevr, severity_of};

/// `SPC_MOD` clamp limits (`digitelRecord.c:96-99`).
const DIGITEL_MAXSP: f64 = 1e-3;
const DIGITEL_MINSP: f64 = 0.0;
const DIGITEL_MAXHY: f64 = 1e-3;
const DIGITEL_MINHY: f64 = 0.0;

/// `flgs` bits — `choiceDigitel.h`.
const MOD_DSPL: u32 = 0x0001;
const MOD_KLCK: u32 = 0x0002;
const MOD_MODS: u32 = 0x0004;
const MOD_BAKE: u32 = 0x0008;
const MOD_SETP: u32 = 0x0010;

/// `spfg` bits, one per setpoint group (`SP1S`..`SP4S`, etc.).
const MOD_SPNS: [u32; 4] = [0x0001, 0x0010, 0x0100, 0x4000];
const MOD_SNHS: [u32; 4] = [0x0002, 0x0020, 0x0200, 0x8000];
const MOD_SNMS: [u32; 4] = [0x0004, 0x0040, 0x0400, 0x1_0000];
const MOD_SNVS: [u32; 4] = [0x0008, 0x0080, 0x0800, 0x2_0000];
const MOD_S3BS: u32 = 0x1000;
const MOD_S3TS: u32 = 0x2000;

/// `menuYesNoYES`.
const YES: u16 = 1;

#[derive(Debug, Clone)]
pub struct DigitelRecord {
    /// `field(INP,DBF_INLINK)` — the record owns the field
    /// (`digitelRecord.dbd`); the loader also mirrors the text into the
    /// common INP, which is where device support reads it.
    pub inp: String,
    /// Controller model / firmware version (MPC/QPC only report them).
    pub modl: PvString,
    pub vers: PvString,
    pub tipe: u16,

    pub val: f64,
    pub lval: f64,

    pub hihi: f64,
    pub lolo: f64,
    pub high: f64,
    pub low: f64,
    pub hhsv: u16,
    pub llsv: u16,
    pub hsv: u16,
    pub lsv: u16,
    pub hyst: f64,
    pub lalm: f64,

    pub dspl: u16,
    pub klck: u16,
    pub mods: u16,
    pub modr: u16,
    pub baks: u16,
    pub bakr: u16,
    pub cool: f64,
    pub cmor: u16,
    pub set: [u16; 4],
    pub accw: f64,
    pub acci: f64,
    pub ptyp: u16,

    // Setpoint groups 1-4.
    pub sps: [f64; 4],
    pub spr: [f64; 4],
    pub shs: [f64; 4],
    pub shr: [f64; 4],
    pub sms: [u16; 4],
    pub smr: [u16; 4],
    pub svs: [u16; 4],
    pub svr: [u16; 4],
    // Group-3 bakeout extras.
    pub s3bs: u16,
    pub s3br: u16,
    pub s3ts: f64,
    pub s3tr: f64,

    pub hopr: f32,
    pub lopr: f32,
    pub hctr: f32,
    pub lctr: f32,
    pub hvtr: f32,
    pub lvtr: f32,
    pub hlpr: f32,
    pub llpr: f32,

    // Simulation links and their fetched values.
    pub siml: PvString,
    pub simm: u16,
    pub slmo: PvString,
    pub svmo: u16,
    pub sls1: PvString,
    pub svs1: u16,
    pub sls2: PvString,
    pub svs2: u16,
    pub slcr: PvString,
    pub svcr: f64,

    pub tonl: u32,
    pub crnt: f64,
    pub volt: f64,
    pub flgs: u32,
    pub spfg: u32,
    pub bkin: u16,

    // `monitor()`'s previous-value shadows.
    pub ival: f64,
    pub ilva: f64,
    pub imod: u16,
    pub ibak: u16,
    pub icol: f64,
    pub isp: [u16; 4],
    pub iacw: f64,
    pub iaci: f64,
    pub ipty: u16,
    pub ibkn: u16,
    pub is_: [f64; 4],
    pub ih: [f64; 4],
    pub im: [u16; 4],
    pub ii: [u16; 4],
    pub ib3: u16,
    pub it3: f64,
    pub iton: u32,
    pub icrn: f64,
    pub ivol: f64,
    pub cycl: i32,
    pub err: i16,
    pub ierr: i16,

    /// Set once device support (or the simulation branch) has produced a value;
    /// C clears `pr->udf` on every such path.
    pub dev_ran: bool,
    /// The `recGblSetSevr(pr, <stat>, INVALID_ALARM)` device support raised:
    /// READ_ALARM from a reply, COMM_ALARM from a refused `queueRequest`.
    pub dev_alarm: Option<u16>,
}

impl Default for DigitelRecord {
    fn default() -> Self {
        Self {
            inp: String::new(),
            modl: PvString::new(),
            vers: PvString::new(),
            tipe: 0,
            val: 0.0,
            lval: 0.0,
            hihi: 1e-6,
            lolo: 1e-12,
            high: 1e-7,
            low: 2e-12,
            hhsv: 0,
            llsv: 0,
            hsv: 0,
            lsv: 0,
            hyst: 0.0,
            lalm: 0.0,
            dspl: 2,
            klck: 0,
            mods: 0,
            modr: 0,
            baks: 0,
            bakr: 0,
            cool: 0.0,
            cmor: 0,
            set: [0; 4],
            accw: 0.0,
            acci: 0.0,
            ptyp: 0,
            sps: [0.0; 4],
            spr: [0.0; 4],
            shs: [0.0; 4],
            shr: [0.0; 4],
            sms: [0; 4],
            smr: [0; 4],
            svs: [0; 4],
            svr: [0; 4],
            s3bs: 0,
            s3br: 0,
            s3ts: 0.0,
            s3tr: 0.0,
            hopr: 1e-4,
            lopr: 1e-11,
            hctr: 0.5,
            lctr: 1e-9,
            hvtr: 7000.0,
            lvtr: 0.0,
            hlpr: -4.0,
            llpr: -11.0,
            siml: PvString::new(),
            simm: 0,
            slmo: PvString::new(),
            svmo: 0,
            sls1: PvString::new(),
            svs1: 0,
            sls2: PvString::new(),
            svs2: 0,
            slcr: PvString::new(),
            svcr: 0.0,
            tonl: 0,
            crnt: 0.0,
            volt: 0.0,
            flgs: 0,
            spfg: 0,
            bkin: 0,
            ival: 0.0,
            ilva: 0.0,
            imod: 0,
            ibak: 0,
            icol: 0.0,
            isp: [0; 4],
            iacw: 0.0,
            iaci: 0.0,
            ipty: 0,
            ibkn: 0,
            is_: [0.0; 4],
            ih: [0.0; 4],
            im: [0; 4],
            ii: [0; 4],
            ib3: 0,
            it3: 0.0,
            iton: 0,
            icrn: 0.0,
            ivol: 0.0,
            cycl: 0,
            err: 0,
            ierr: 0,
            dev_ran: false,
            dev_alarm: None,
        }
    }
}

record_fields! {
    get_scalar, put_scalar, DigitelRecord;
    "TYPE": Enum = tipe;
    "VAL": Double = val;
    "LVAL": Double = lval;
    "HIHI": Double = hihi;
    "LOLO": Double = lolo;
    "HIGH": Double = high;
    "LOW": Double = low;
    "HHSV": Enum = hhsv;
    "LLSV": Enum = llsv;
    "HSV": Enum = hsv;
    "LSV": Enum = lsv;
    "HYST": Double = hyst;
    "LALM": Double = lalm;
    "DSPL": Enum = dspl;
    "KLCK": Enum = klck;
    "MODS": Enum = mods;
    "MODR": Enum = modr;
    "BAKS": Enum = baks;
    "BAKR": Enum = bakr;
    "COOL": Double = cool;
    "CMOR": Enum = cmor;
    "ACCW": Double = accw;
    "ACCI": Double = acci;
    "PTYP": Enum = ptyp;
    "S3BS": Enum = s3bs;
    "S3BR": Enum = s3br;
    "S3TS": Double = s3ts;
    "S3TR": Double = s3tr;
    "HOPR": Float = hopr;
    "LOPR": Float = lopr;
    "HCTR": Float = hctr;
    "LCTR": Float = lctr;
    "HVTR": Float = hvtr;
    "LVTR": Float = lvtr;
    "HLPR": Float = hlpr;
    "LLPR": Float = llpr;
    "SIMM": Enum = simm;
    "SVMO": Enum = svmo;
    "SVS1": Enum = svs1;
    "SVS2": Enum = svs2;
    "SVCR": Double = svcr;
    "TONL": ULong = tonl;
    "CRNT": Double = crnt;
    "VOLT": Double = volt;
    "FLGS": ULong = flgs;
    "SPFG": ULong = spfg;
    "BKIN": Enum = bkin;
    "IVAL": Double = ival;
    "ILVA": Double = ilva;
    "IMOD": Enum = imod;
    "IBAK": Enum = ibak;
    "ICOL": Double = icol;
    "IACW": Double = iacw;
    "IACI": Double = iaci;
    "IPTY": Enum = ipty;
    "IBKN": Enum = ibkn;
    "IB3": Enum = ib3;
    "IT3": Double = it3;
    "ITON": ULong = iton;
    "ICRN": Double = icrn;
    "IVOL": Double = ivol;
    "CYCL": Long = cycl;
    "ERR": Short = err;
    "IERR": Short = ierr;
}

/// Indexed setpoint-group fields. Tag identifies the array; the returned index
/// is zero-based.
fn indexed(name: &str) -> Option<(&'static str, usize)> {
    let (tag, digit) = match name.as_bytes() {
        [b'S', b'P', d, b'S'] => ("SPnS", d),
        [b'S', b'P', d, b'R'] => ("SPnR", d),
        [b'S', d, b'H', b'S'] => ("SnHS", d),
        [b'S', d, b'H', b'R'] => ("SnHR", d),
        [b'S', d, b'M', b'S'] => ("SnMS", d),
        [b'S', d, b'M', b'R'] => ("SnMR", d),
        [b'S', d, b'V', b'S'] => ("SnVS", d),
        [b'S', d, b'V', b'R'] => ("SnVR", d),
        [b'S', b'E', b'T', d] => ("SETn", d),
        [b'I', b'S', b'P', d] => ("ISPn", d),
        [b'I', b'S', d] => ("ISn", d),
        [b'I', b'H', d] => ("IHn", d),
        [b'I', b'M', d] => ("IMn", d),
        [b'I', b'I', d] => ("IIn", d),
        _ => return None,
    };
    let n = (*digit as char).to_digit(10)? as usize;
    (1..=4).contains(&n).then_some((tag, n - 1))
}

impl DigitelRecord {
    fn get_indexed(&self, name: &str) -> Option<EpicsValue> {
        let (tag, i) = indexed(name)?;
        Some(match tag {
            "SPnS" => EpicsValue::Double(self.sps[i]),
            "SPnR" => EpicsValue::Double(self.spr[i]),
            "SnHS" => EpicsValue::Double(self.shs[i]),
            "SnHR" => EpicsValue::Double(self.shr[i]),
            "SnMS" => EpicsValue::Enum(self.sms[i]),
            "SnMR" => EpicsValue::Enum(self.smr[i]),
            "SnVS" => EpicsValue::Enum(self.svs[i]),
            "SnVR" => EpicsValue::Enum(self.svr[i]),
            "SETn" => EpicsValue::Enum(self.set[i]),
            "ISPn" => EpicsValue::Enum(self.isp[i]),
            "ISn" => EpicsValue::Double(self.is_[i]),
            "IHn" => EpicsValue::Double(self.ih[i]),
            "IMn" => EpicsValue::Enum(self.im[i]),
            _ => EpicsValue::Enum(self.ii[i]),
        })
    }

    fn put_indexed(&mut self, name: &str, value: EpicsValue) -> Option<CaResult<()>> {
        let (tag, i) = indexed(name)?;
        Some(match (tag, value) {
            ("SPnS", EpicsValue::Double(v)) => {
                self.sps[i] = v;
                Ok(())
            }
            ("SPnR", EpicsValue::Double(v)) => {
                self.spr[i] = v;
                Ok(())
            }
            ("SnHS", EpicsValue::Double(v)) => {
                self.shs[i] = v;
                Ok(())
            }
            ("SnHR", EpicsValue::Double(v)) => {
                self.shr[i] = v;
                Ok(())
            }
            ("SnMS", EpicsValue::Enum(v)) => {
                self.sms[i] = v;
                Ok(())
            }
            ("SnMR", EpicsValue::Enum(v)) => {
                self.smr[i] = v;
                Ok(())
            }
            ("SnVS", EpicsValue::Enum(v)) => {
                self.svs[i] = v;
                Ok(())
            }
            ("SnVR", EpicsValue::Enum(v)) => {
                self.svr[i] = v;
                Ok(())
            }
            ("SETn", EpicsValue::Enum(v)) => {
                self.set[i] = v;
                Ok(())
            }
            ("ISPn", EpicsValue::Enum(v)) => {
                self.isp[i] = v;
                Ok(())
            }
            ("ISn", EpicsValue::Double(v)) => {
                self.is_[i] = v;
                Ok(())
            }
            ("IHn", EpicsValue::Double(v)) => {
                self.ih[i] = v;
                Ok(())
            }
            ("IMn", EpicsValue::Enum(v)) => {
                self.im[i] = v;
                Ok(())
            }
            ("IIn", EpicsValue::Enum(v)) => {
                self.ii[i] = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        })
    }

    fn get_string(&self, name: &str) -> Option<EpicsValue> {
        let s = match name {
            "MODL" => &self.modl,
            "VERS" => &self.vers,
            "SIML" => &self.siml,
            "SLMO" => &self.slmo,
            "SLS1" => &self.sls1,
            "SLS2" => &self.sls2,
            "SLCR" => &self.slcr,
            _ => return None,
        };
        Some(EpicsValue::String(s.clone()))
    }

    fn put_string(&mut self, name: &str, value: EpicsValue) -> Option<CaResult<()>> {
        let slot = match name {
            "MODL" => &mut self.modl,
            "VERS" => &mut self.vers,
            "SIML" => &mut self.siml,
            "SLMO" => &mut self.slmo,
            "SLS1" => &mut self.sls1,
            "SLS2" => &mut self.sls2,
            "SLCR" => &mut self.slcr,
            _ => return None,
        };
        Some(match value {
            EpicsValue::String(s) => {
                *slot = s;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        })
    }

    /// C `digitelRecord.c::checkAlarms`, minus the leading `udf` branch, which
    /// the framework's `rec_gbl_check_udf` owns.
    ///
    /// C narrows `hihi/lolo/high/low/hyst/lalm` to `float` but keeps `val`
    /// `double`; a `float`-narrowed limit is compared against the full-precision
    /// pressure. The narrowing is reproduced so a limit that is not exactly
    /// representable in `float` trips at the same boundary as upstream.
    fn limit_alarms(&mut self, common: &mut CommonFields) {
        let val = self.val;
        let hyst = self.hyst as f32 as f64;
        let lalm = self.lalm as f32 as f64;

        for (sevr_index, stat, limit, over) in [
            (
                self.hhsv,
                alarm_status::HIHI_ALARM,
                self.hihi as f32 as f64,
                true,
            ),
            (
                self.llsv,
                alarm_status::LOLO_ALARM,
                self.lolo as f32 as f64,
                false,
            ),
            (
                self.hsv,
                alarm_status::HIGH_ALARM,
                self.high as f32 as f64,
                true,
            ),
            (
                self.lsv,
                alarm_status::LOW_ALARM,
                self.low as f32 as f64,
                false,
            ),
        ] {
            if sevr_index == 0 {
                continue;
            }
            let sevr = severity_of(sevr_index);
            let tripped = if over {
                val >= limit || (lalm == limit && val >= limit - hyst)
            } else {
                val <= limit || (lalm == limit && val <= limit + hyst)
            };
            if tripped {
                if set_sevr(common, stat, sevr) {
                    self.lalm = limit;
                }
                return;
            }
        }
        // Out of alarm by at least HYST: the full-precision pressure latches.
        self.lalm = val;
    }
}

impl Record for DigitelRecord {
    fn record_type(&self) -> &'static str {
        "digitel"
    }

    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        if name == "INP" {
            return Some(EpicsValue::String(self.inp.clone().into()));
        }
        get_scalar(self, name)
            .or_else(|| self.get_indexed(name))
            .or_else(|| self.get_string(name))
    }

    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        if name == "INP" {
            return match value {
                EpicsValue::String(v) => {
                    self.inp = v.as_str_lossy().into_owned();
                    Ok(())
                }
                _ => Err(CaError::TypeMismatch(name.into())),
            };
        }
        if let Some(r) = self.put_indexed(name, value.clone()) {
            return r;
        }
        if let Some(r) = self.put_string(name, value.clone()) {
            return r;
        }
        put_scalar(self, name, value)
    }

    fn declared_fields(&self) -> &'static [FieldDesc] {
        DIGITEL_FIELDS
    }

    /// `pp(TRUE)` in `digitelRecord.dbd`.
    fn process_passive_fields(&self) -> &'static [&'static str] {
        &[
            "HIHI", "LOLO", "HIGH", "LOW", "HHSV", "LLSV", "HSV", "LSV", "DSPL", "KLCK", "MODS",
            "BAKS", "TYPE", "SP1S", "S1HS", "S1MS", "S1VS", "SP2S", "S2HS", "S2MS", "S2VS", "SP3S",
            "S3HS", "S3MS", "S3VS", "S3BS", "S3TS", "SP4S", "S4HS", "S4MS", "S4VS",
        ]
    }

    /// C `digitelRecord.c::special` — record which `SPC_MOD` field changed, and
    /// clamp the setpoint / hysteresis fields. `TYPE` carries `SPC_MOD` but the
    /// C `special()` has no arm for it, so it is a no-op here too.
    fn special(&mut self, field: &str, after: bool, _common: &CommonFields) -> CaResult<()> {
        if !after {
            return Ok(());
        }
        match field {
            "DSPL" => self.flgs |= MOD_DSPL,
            "KLCK" => self.flgs |= MOD_KLCK,
            "MODS" => self.flgs |= MOD_MODS,
            "BAKS" => self.flgs |= MOD_BAKE,
            "S3BS" => {
                self.spfg |= MOD_S3BS;
                self.flgs |= MOD_SETP;
            }
            "S3TS" => {
                self.spfg |= MOD_S3TS;
                self.flgs |= MOD_SETP;
            }
            _ => match indexed(field) {
                Some(("SPnS", i)) => {
                    self.sps[i] = self.sps[i].clamp(DIGITEL_MINSP, DIGITEL_MAXSP);
                    self.spfg |= MOD_SPNS[i];
                    self.flgs |= MOD_SETP;
                }
                Some(("SnHS", i)) => {
                    self.shs[i] = self.shs[i].clamp(DIGITEL_MINHY, DIGITEL_MAXHY);
                    self.spfg |= MOD_SNHS[i];
                    self.flgs |= MOD_SETP;
                }
                Some(("SnMS", i)) => {
                    self.spfg |= MOD_SNMS[i];
                    self.flgs |= MOD_SETP;
                }
                Some(("SnVS", i)) => {
                    self.spfg |= MOD_SNVS[i];
                    self.flgs |= MOD_SETP;
                }
                _ => {}
            },
        }
        Ok(())
    }

    /// C `digitelRecord.c::process`'s simulation branch. The device-support
    /// `read()` runs the real hardware exchange (and latches the `I*` shadows);
    /// this override supplies the values a simulated pump would report.
    ///
    /// C reads `SLMO`/`SLS1`/`SLS2`/`SLCR` into `SVMO`/`SVS1`/`SVS2`/`SVCR`
    /// through `dbGetLink` inside this branch; the framework fetches those
    /// links (see [`Self::multi_input_links`]) before `process` runs, so the
    /// values are already in place.
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        if self.simm == YES {
            self.modr = self.svmo;
            self.volt = if self.modr == 1 { 6000.0 } else { 0.0 };
            self.set[0] = self.svs1;
            self.set[1] = self.svs2;
            self.crnt = self.svcr;
            if self.modr == 0 {
                self.crnt = 0.0;
            }
            self.val = 0.005 * (self.crnt / 8.0);
            self.lval = if self.val <= 0.0 {
                -10.0
            } else {
                self.val.log10()
            };
            // C `pdg->udf = 0`.
            self.dev_ran = true;
        }
        Ok(ProcessOutcome::complete())
    }

    /// C reads `SIML`→`SIMM` every cycle, then in simulation mode reads
    /// `SLMO`/`SLS1`/`SLS2`/`SLCR`. The framework fetches all five every cycle;
    /// the extra four fetches are inert outside the simulation branch, which is
    /// the only consumer of `SVMO`/`SVS1`/`SVS2`/`SVCR`.
    fn multi_input_links(&self) -> &'static [(&'static str, &'static str)] {
        &[
            ("SIML", "SIMM"),
            ("SLMO", "SVMO"),
            ("SLS1", "SVS1"),
            ("SLS2", "SVS2"),
            ("SLCR", "SVCR"),
        ]
    }

    /// C `digitelRecord.c::monitor`: a readback posts when it differs from
    /// its `I*` copy or the alarm changed, and MODL/TYPE/VERS post every
    /// cycle, each with `recGblResetAlarms | DBE_VALUE | DBE_LOG`. The copies
    /// are taken before I/O, by device support's `read_begin`.
    fn monitor(&mut self, m: &mut Monitor<'_>) {
        static READBACKS: [FieldIx; 35] = declared_set(
            DIGITEL_FIELDS,
            [
                "VAL", "LVAL", "MODR", "BAKR", "COOL", "BKIN", "SET1", "SET2", "SET3", "SET4",
                "ACCW", "ACCI", "PTYP", "SP1R", "S1HR", "S1MR", "S1VR", "SP2R", "S2HR", "S2MR",
                "S2VR", "SP3R", "S3HR", "S3MR", "S3VR", "S3BR", "S3TR", "SP4R", "S4HR", "S4MR",
                "S4VR", "TONL", "CRNT", "VOLT", "ERR",
            ],
        );
        static ALWAYS: [FieldIx; 3] = declared_set(DIGITEL_FIELDS, ["MODL", "TYPE", "VERS"]);
        let alarm = !m.alarm_mask().is_empty();
        let mask = m.alarm_mask() | EventMask::VALUE | EventMask::LOG;
        let moved = [
            self.ival != self.val,
            self.ilva != self.lval,
            self.imod != self.modr,
            self.ibak != self.bakr,
            self.icol != self.cool,
            self.ibkn != self.bkin,
            self.isp[0] != self.set[0],
            self.isp[1] != self.set[1],
            self.isp[2] != self.set[2],
            self.isp[3] != self.set[3],
            self.iacw != self.accw,
            self.iaci != self.acci,
            self.ipty != self.ptyp,
            self.is_[0] != self.spr[0],
            self.ih[0] != self.shr[0],
            self.im[0] != self.smr[0],
            self.ii[0] != self.svr[0],
            self.is_[1] != self.spr[1],
            self.ih[1] != self.shr[1],
            self.im[1] != self.smr[1],
            self.ii[1] != self.svr[1],
            self.is_[2] != self.spr[2],
            self.ih[2] != self.shr[2],
            self.im[2] != self.smr[2],
            self.ii[2] != self.svr[2],
            self.ib3 != self.s3br,
            self.it3 != self.s3tr,
            self.is_[3] != self.spr[3],
            self.ih[3] != self.shr[3],
            self.im[3] != self.smr[3],
            self.ii[3] != self.svr[3],
            self.iton != self.tonl,
            self.icrn != self.crnt,
            self.ivol != self.volt,
            self.ierr != self.err,
        ];
        for (&ix, moved) in READBACKS.iter().zip(moved) {
            if alarm || moved {
                m.post_ix(ix, mask);
            }
        }
        for &ix in &ALWAYS {
            m.post_ix(ix, mask);
        }
    }

    fn check_alarms(&mut self, common: &mut CommonFields) {
        if let Some(stat) = self.dev_alarm {
            set_sevr(common, stat, AlarmSeverity::Invalid);
        }
        if common.udf != 0 {
            return;
        }
        self.limit_alarms(common);
    }

    fn value_is_undefined(&self) -> bool {
        !self.dev_ran
    }

    /// C `get_precision` / `get_graphic_double` / `get_control_double` /
    /// `get_alarm_double`.
    fn field_metadata_override(&self, field: &str) -> Option<FieldMetadataOverride> {
        let precision = Some(match field {
            "VAL" | "CRNT" => 1,
            "LVAL" => 2,
            _ => 0,
        });

        let is_hys = matches!(indexed(field), Some(("SnHS" | "SnHR", _)));
        let is_sp = matches!(indexed(field), Some(("SPnS" | "SPnR", _)));

        let disp_limits = if is_hys {
            Some((DIGITEL_MAXHY, DIGITEL_MINHY))
        } else if is_sp {
            Some((DIGITEL_MAXSP, DIGITEL_MINSP))
        } else {
            match field {
                "VAL" => Some((self.hopr as f64, self.lopr as f64)),
                "CRNT" => Some((self.hctr as f64, self.lctr as f64)),
                "LVAL" => Some((self.hlpr as f64, self.llpr as f64)),
                "VOLT" => Some((self.hvtr as f64, self.lvtr as f64)),
                _ => rec_gbl_range(DIGITEL_FIELDS, field),
            }
        };

        // VAL is not listed: C hands it to `recGblGetControlDouble`.
        let ctrl_limits = if matches!(indexed(field), Some(("SnHS", _))) {
            Some((DIGITEL_MAXHY, DIGITEL_MINHY))
        } else if matches!(indexed(field), Some(("SPnS", _))) {
            Some((DIGITEL_MAXSP, DIGITEL_MINSP))
        } else {
            rec_gbl_range(DIGITEL_FIELDS, field)
        };

        let alarm_limits = match field {
            "VAL" => Some((self.hihi, self.high, self.low, self.lolo)),
            _ => rec_gbl_alarm(DIGITEL_FIELDS, field),
        };

        Some(FieldMetadataOverride {
            precision,
            disp_limits,
            ctrl_limits,
            alarm_limits,
            ..FieldMetadataOverride::default()
        })
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn common() -> CommonFields {
        let mut common = CommonFields::default();
        common.udf = 0;
        common
    }

    #[test]
    fn every_declared_field_is_readable() {
        let r = DigitelRecord::default();
        for f in r.declared_fields() {
            assert!(r.get_field(f.name).is_some(), "{} unreadable", f.name);
        }
    }

    #[test]
    fn indexed_names_map_to_the_right_slot() {
        let mut r = DigitelRecord::default();
        r.put_field("SP2S", EpicsValue::Double(3e-4)).unwrap();
        assert_eq!(r.sps[1], 3e-4);
        r.put_field("S4VS", EpicsValue::Enum(1)).unwrap();
        assert_eq!(r.svs[3], 1);
        r.set[2] = 1;
        assert_eq!(r.get_field("SET3"), Some(EpicsValue::Enum(1)));
        r.is_[0] = 1.5;
        assert_eq!(r.get_field("IS1"), Some(EpicsValue::Double(1.5)));
        // `ISP1` must not be read as `IS` with a `P1` index.
        r.isp[0] = 1;
        assert_eq!(r.get_field("ISP1"), Some(EpicsValue::Enum(1)));
        assert_eq!(r.get_field("SP5S"), None);
    }

    #[test]
    fn group3_bakeout_fields_are_scalars_not_indexed() {
        assert_eq!(indexed("S3BS"), None);
        assert_eq!(indexed("S3TS"), None);
        assert_eq!(indexed("S3HS"), Some(("SnHS", 2)));
    }

    #[test]
    fn special_sets_the_flag_bits() {
        let mut r = DigitelRecord::default();
        r.special("DSPL", true, &CommonFields::default()).unwrap();
        assert_eq!(r.flgs, MOD_DSPL);

        let mut r = DigitelRecord::default();
        r.special("S2MS", true, &CommonFields::default()).unwrap();
        assert_eq!(r.spfg, MOD_SNMS[1]);
        assert_eq!(r.flgs, MOD_SETP);

        // The "before" callback latches nothing.
        let mut r = DigitelRecord::default();
        r.special("DSPL", false, &CommonFields::default()).unwrap();
        assert_eq!(r.flgs, 0);
    }

    #[test]
    fn special_clamps_setpoints_to_the_1e_minus_3_ceiling() {
        let mut r = DigitelRecord::default();
        r.sps[0] = 1.0; // way above the ceiling
        r.special("SP1S", true, &CommonFields::default()).unwrap();
        assert_eq!(r.sps[0], DIGITEL_MAXSP);
        assert_eq!(r.spfg, MOD_SPNS[0]);
        assert_eq!(r.flgs, MOD_SETP);

        r.shs[2] = -1.0; // below the floor
        r.special("S3HS", true, &CommonFields::default()).unwrap();
        assert_eq!(r.shs[2], DIGITEL_MINHY);
        assert!(r.spfg & MOD_SNHS[2] != 0);
    }

    #[test]
    fn type_special_is_a_no_op() {
        let mut r = DigitelRecord::default();
        r.special("TYPE", true, &CommonFields::default()).unwrap();
        assert_eq!(r.flgs, 0);
        assert_eq!(r.spfg, 0);
    }

    #[test]
    fn simulation_math_drives_val_from_the_current_link() {
        let mut r = DigitelRecord {
            simm: YES,
            svmo: 1, // OPER
            svcr: 8.0,
            ..Default::default()
        };
        r.process().unwrap();
        assert_eq!(r.modr, 1);
        assert_eq!(r.volt, 6000.0);
        assert_eq!(r.crnt, 8.0);
        assert_eq!(r.val, 0.005 * (8.0 / 8.0));
        assert_eq!(r.lval, r.val.log10());
        assert!(r.dev_ran);
    }

    #[test]
    fn simulation_standby_zeroes_current_and_floors_lval() {
        let mut r = DigitelRecord {
            simm: YES,
            svmo: 0, // STBY
            svcr: 8.0,
            ..Default::default()
        };
        r.process().unwrap();
        assert_eq!(r.modr, 0);
        assert_eq!(r.volt, 0.0);
        assert_eq!(r.crnt, 0.0);
        assert_eq!(r.val, 0.0);
        assert_eq!(r.lval, -10.0);
    }

    #[test]
    fn process_is_inert_outside_simulation_mode() {
        let mut r = DigitelRecord {
            simm: 0,
            val: 1e-9,
            ..Default::default()
        };
        r.process().unwrap();
        assert_eq!(r.val, 1e-9);
        assert!(!r.dev_ran);
    }

    /// `digitelRecord.c::monitor`: an alarm change posts every readback even
    /// though none left its `I*` copy, and MODL posts on every cycle.
    #[test]
    fn an_alarm_change_posts_every_readback() {
        use epics_rs::base::runtime::task::{background_arm, test_block_on};
        use epics_rs::base::server::database::PvDatabase;
        use epics_rs::base::types::DbFieldType;

        background_arm();
        test_block_on(async {
            let db = PvDatabase::new();
            let rec = DigitelRecord {
                dev_ran: true,
                hhsv: 2, // MAJOR
                ..Default::default()
            };
            db.add_record("DG", Box::new(rec)).await.unwrap();
            let cell = db.get_record("DG").unwrap();
            let sub = |field, ty| cell.write().add_subscriber(field, 1, ty, 0x07).unwrap();
            let mut crnt = sub("CRNT", DbFieldType::Double);
            let mut s4vr = sub("S4VR", DbFieldType::Double);
            let mut modl = sub("MODL", DbFieldType::String);
            db.process_record("DG").await.unwrap();
            for rx in [&mut crnt, &mut s4vr, &mut modl] {
                while rx.try_recv().is_ok() {}
            }

            db.process_record("DG").await.unwrap();
            assert!(crnt.try_recv().is_err(), "a quiet cycle posted CRNT");
            assert!(modl.try_recv().is_ok(), "MODL skipped a cycle");

            cell.write()
                .record
                .put_field("HIHI", EpicsValue::Double(-1.0))
                .unwrap();
            db.process_record("DG").await.unwrap();
            for rx in [&mut crnt, &mut s4vr] {
                let ev = rx.try_recv().expect("no readback post on the alarm change");
                assert!(ev.mask().contains(EventMask::ALARM | EventMask::VALUE));
            }
        });
    }

    #[test]
    fn alarms_check_val_against_narrowed_limits() {
        let mut r = DigitelRecord {
            dev_ran: true,
            hhsv: 2, // MAJOR
            hihi: 1e-6,
            val: 1e-5,
            ..Default::default()
        };
        let mut c = common();
        r.check_alarms(&mut c);
        assert_eq!(c.nsta, alarm_status::HIHI_ALARM);
        assert_eq!(c.nsev, AlarmSeverity::Major);
        assert_eq!(r.lalm, 1e-6f32 as f64);
    }

    #[test]
    fn no_alarm_latches_the_full_precision_value() {
        let mut r = DigitelRecord {
            dev_ran: true,
            hhsv: 0,
            val: 1e-5,
            ..Default::default()
        };
        let mut c = common();
        r.check_alarms(&mut c);
        assert_eq!(c.nsev, AlarmSeverity::NoAlarm);
        assert_eq!(r.lalm, 1e-5);
    }

    #[test]
    fn a_read_alarm_is_invalid_and_survives_the_limit_chain() {
        let mut r = DigitelRecord {
            dev_ran: true,
            dev_alarm: Some(alarm_status::READ_ALARM),
            hhsv: 1, // MINOR limit cannot outrank INVALID
            hihi: 1e-6,
            val: 1e-5,
            ..Default::default()
        };
        let mut c = common();
        r.check_alarms(&mut c);
        assert_eq!(c.nsta, alarm_status::READ_ALARM);
        assert_eq!(c.nsev, AlarmSeverity::Invalid);
    }

    #[test]
    fn an_undefined_record_skips_the_limit_check() {
        let mut r = DigitelRecord {
            hhsv: 1,
            hihi: 1e-6,
            val: 1e-5,
            ..Default::default()
        };
        let mut c = common();
        c.udf = 1;
        r.check_alarms(&mut c);
        assert_eq!(c.nsev, AlarmSeverity::NoAlarm);
    }

    #[test]
    fn metadata_precision_and_limits_follow_the_field() {
        let r = DigitelRecord::default();
        assert_eq!(r.field_metadata_override("VAL").unwrap().precision, Some(1));
        assert_eq!(
            r.field_metadata_override("LVAL").unwrap().precision,
            Some(2)
        );
        assert_eq!(
            r.field_metadata_override("CRNT").unwrap().precision,
            Some(1)
        );
        assert_eq!(
            r.field_metadata_override("MODR").unwrap().precision,
            Some(0)
        );
        assert_eq!(
            r.field_metadata_override("SP1S").unwrap().ctrl_limits,
            Some((DIGITEL_MAXSP, DIGITEL_MINSP))
        );
        assert_eq!(
            r.field_metadata_override("S2HS").unwrap().disp_limits,
            Some((DIGITEL_MAXHY, DIGITEL_MINHY))
        );
        assert_eq!(
            r.field_metadata_override("VAL").unwrap().alarm_limits,
            Some((1e-6, 1e-7, 2e-12, 1e-12))
        );
        // Unlisted: `recGblGetAlarmDouble`'s four NaN.
        let (a, b, c, d) = r
            .field_metadata_override("CRNT")
            .unwrap()
            .alarm_limits
            .unwrap();
        assert!([a, b, c, d].iter().all(|v| v.is_nan()));
        // VAL's control limits are `recGblGetControlDouble`'s DBF_DOUBLE range.
        assert_eq!(
            r.field_metadata_override("VAL").unwrap().ctrl_limits,
            Some((1e300, -1e300))
        );
    }

    #[test]
    fn string_fields_round_trip() {
        let mut r = DigitelRecord::default();
        r.put_field(
            "MODL",
            EpicsValue::String(PvString::from_bytes(&b"MPC2"[..])),
        )
        .unwrap();
        assert_eq!(
            r.get_field("MODL"),
            Some(EpicsValue::String(PvString::from_bytes(&b"MPC2"[..])))
        );
        r.put_field(
            "SIML",
            EpicsValue::String(PvString::from_bytes(&b"sim.VAL"[..])),
        )
        .unwrap();
        assert_eq!(r.siml.as_bytes(), b"sim.VAL");
    }
}
