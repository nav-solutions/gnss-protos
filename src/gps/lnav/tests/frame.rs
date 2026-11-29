//! GPS/QZSS 30s scale tests
use crate::{
    gps::lnav::{
        test_vectors::{on_air, UBLOX_G25_STREAM},
        tests::GpsQzssLnavFrameBinDecoder,
        GpsQzssLnavFrame, GpsQzssLnavFrameBuilder, GpsQzssLnavSubfDecoder,
        GPS_LNAV_FRAME_DURATION_S, GPS_LNAV_FRAME_ITEMS, GPS_LNAV_WORD_BITS,
    },
    tests::init_logger,
    BigEndian, BitWriteStream,
};

use hifitime::{Epoch, Unit};

use log::debug;

use std::str::FromStr;

// UBLOX G25
#[test]
fn ublox_g25_stream() {
    init_logger();

    let mut bytes = Vec::new();

    {
        let mut w = BitWriteStream::new(&mut bytes, BigEndian);
        // creates random offset
        w.write_int(0x0, 5).unwrap();

        for words in UBLOX_G25_STREAM.iter() {
            for word in on_air(*words).iter() {
                w.write_int(*word, GPS_LNAV_WORD_BITS).unwrap();
            }
        }

        // creates random 0 insertions
        w.write_int(0, 8).unwrap();
    }

    let mut pos = 0;
    let mut decoder = GpsQzssLnavSubfDecoder::default();
    let mut builder = GpsQzssLnavFrameBuilder::default();

    let mut subframes = 0;
    let mut frames = 0;

    loop {
        let (consumed, sbf) = decoder.decode(&bytes, pos);
        pos += consumed;

        match sbf {
            Some(sbf) => {
                debug!("parsed {:?}", sbf);
                subframes += 1;
                match builder.push_sbf(sbf) {
                    Some(frame) => {
                        frames += 1;
                        debug!("collected {:?}", sbf);
                        assert_eq!(subframes, frames * GPS_LNAV_FRAME_ITEMS + 0);
                    },
                    None => {},
                }
            },
            None => break,
        }
    }
    assert_eq!(frames, 18);
    assert_eq!(subframes, 18 * GPS_LNAV_FRAME_ITEMS + 4);
}

/// Verifies 30s burst (frames) rotation correctness
fn run_30s_bursts_test(fullpath: &str, sv_id: u8, t0: Epoch, tlast: Epoch, count: usize) {
    let mut frames = 0;
    let mut past_frame = Option::<GpsQzssLnavFrame>::None;
    let mut decoder = GpsQzssLnavFrameBinDecoder::new(fullpath);

    while let Some(frame) = decoder.parse_next() {
        debug!("parsed frame: {:?}", frame);

        let (eph_1, eph_2, eph_3, alm_4, alm_5) = (
            frame.eph_1(),
            frame.eph_2(),
            frame.eph_3(),
            frame.alm_4(),
            frame.alm_5(),
        );

        assert_eq!(eph_1.telemetry.message, 1);
        assert_eq!(eph_2.telemetry.message, 2);
        assert_eq!(eph_3.telemetry.message, 3);
        assert_eq!(alm_4.telemetry.message, 4);
        assert_eq!(alm_5.telemetry.message, 5);

        let (sbf1, sbf2, sbf3, sbf4, sbf5) = (
            eph_1
                .subframe
                .as_eph1()
                .unwrap_or_else(|| panic!("invalid rotation: expecting EPH-1")),
            eph_2
                .subframe
                .as_eph2()
                .unwrap_or_else(|| panic!("invalid rotation: expecting EPH-2")),
            eph_3
                .subframe
                .as_eph3()
                .unwrap_or_else(|| panic!("invalid rotation: expecting EPH-3")),
            alm_4
                .subframe
                .as_alm4()
                .unwrap_or_else(|| panic!("invalid rotation: expecting ALM-4")),
            alm_5
                .subframe
                .as_alm5()
                .unwrap_or_else(|| panic!("invalid rotation: expecting ALM-5")),
        );

        assert_eq!(sbf4.sv_id(), sv_id);
        assert_eq!(sbf5.sv_id(), sv_id);

        let transmission_epoch = frame.transmission_epoch(t0);

        match past_frame {
            Some(past_frame) => {
                let dt = (past_frame.transmission_epoch(t0) - transmission_epoch)
                    .to_unit(Unit::Second)
                    .round() as u32;
                assert_eq!(dt, GPS_LNAV_FRAME_DURATION_S, "invalid burst duration");
            },
            None => {
                // test first frame
                assert_eq!(frame.transmission_epoch(t0), t0);
            },
        }
        frames += 1;
        past_frame = Some(frame);
    }

    assert_eq!(frames, count);
}

/// Verifies ESCB00DNK G15 (sync) burst correctness
#[test]
#[ignore]
fn test_esbcdnk_unsync_g15() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("debug")).init();

    run_30s_bursts_test(
        "data/GPS/UNSYNC/ESBC00DNK_G15.bin",
        15,
        Epoch::from_str("2020-06-25T00:00:00 UTC").unwrap(),
        Epoch::from_str("2020-06-26T00:00:00 UTC").unwrap(),
        1,
    );
}
