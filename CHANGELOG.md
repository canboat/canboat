# Changelog
All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

Sections can be: Added Changed Deprecated Removed Fixed Security.

## [10.2.0](https://github.com/canboat/canboat/compare/v10.1.0...v10.2.0) (2026-12-27)


### Added

* **127491:** Electric Energy Storage PGNs follow MG's published layout ([#1288](https://github.com/canboat/canboat/issues/1288)) ([e69b7ca](https://github.com/canboat/canboat/commit/e69b7cacdfe2086561b1253597cedfa20fae9cf7))
* **cli:** canboat probe finds NMEA 2000 gateways and CAN adapters ([#1292](https://github.com/canboat/canboat/issues/1292)) ([4509596](https://github.com/canboat/canboat/commit/45095969039ab1480730d3da2e851aee530f7d1f))
* **device:** send to gateways at the rate they take, and report bus load from the frames' bits ([#1291](https://github.com/canboat/canboat/issues/1291)) ([c202548](https://github.com/canboat/canboat/commit/c20254826d5f1edb5403aa479c974407c0a16b68))
* **ebyte:** support the EByte ECAN-E01 and ECAN-W01 CAN gateways ([#1271](https://github.com/canboat/canboat/issues/1271)) ([d24f5f1](https://github.com/canboat/canboat/commit/d24f5f134d924f6ab030f3afe7923315e5d6d09e))
* **gs-usb:** support candleLight CAN adapters without a kernel driver ([#1273](https://github.com/canboat/canboat/issues/1273)) ([431a4eb](https://github.com/canboat/canboat/commit/431a4eb9c6fb030e73c83dad8ba7d39e9342d8bc))
* **io:** write to an adapter as fast as its bus takes the frames ([#1290](https://github.com/canboat/canboat/issues/1290)) ([23abe45](https://github.com/canboat/canboat/commit/23abe45be3bf7772e98a5a415f371eac87bc933d))
* **simnet:** name the keys of the NAC-3 and H5000 captures ([#1303](https://github.com/canboat/canboat/issues/1303)) ([dab64be](https://github.com/canboat/canboat/commit/dab64be1a03fde86982116ff5a2e9f046b75e212))
* **simnet:** name the remaining autopilot settings of the NAC-3 ([#1304](https://github.com/canboat/canboat/issues/1304)) ([cb4239b](https://github.com/canboat/canboat/commit/cb4239b2df191b787e7f56ac95cac12323e73f3c)), refs [#1234](https://github.com/canboat/canboat/issues/1234)
* **slcan:** support SLCAN serial CAN adapters on every platform ([#1272](https://github.com/canboat/canboat/issues/1272)) ([afda4af](https://github.com/canboat/canboat/commit/afda4afb4293aa25973076548318e1252faaeb76))
* **usb-can-a:** open the adapter directly over USB, without a serial driver ([#1274](https://github.com/canboat/canboat/issues/1274)) ([2373f7c](https://github.com/canboat/canboat/commit/2373f7cd2d907aa7e5d21c278f99c2516fafbaec))
* **victron:** decode temperatures sent as signed degrees Celsius ([#1301](https://github.com/canboat/canboat/issues/1301)) ([b00ec4b](https://github.com/canboat/canboat/commit/b00ec4bc32a2cf858761b27234d09f6e0c4e76e9))


### Fixed

* **analyze:** let a PGN filter find messages sent with ISO TP ([#1295](https://github.com/canboat/canboat/issues/1295)) ([1a3234e](https://github.com/canboat/canboat/commit/1a3234e45ff0fb08688f2b4e1e75df29d3d48232))
* **convert:** binary inputs to RAW ASCII, write errors, --from on containers ([#1281](https://github.com/canboat/canboat/issues/1281)) ([e09caf5](https://github.com/canboat/canboat/commit/e09caf54360569b9bd171e129774ede305aac43c))
* **device:** try an adapter that cannot send less and less often ([#1298](https://github.com/canboat/canboat/issues/1298)) ([52789fc](https://github.com/canboat/canboat/commit/52789fc33d6af70314bc693183be6ef47331da59))
* **io:** open serial ports with serial2, so writes go out on Windows while a read waits ([#1282](https://github.com/canboat/canboat/issues/1282)) ([f459062](https://github.com/canboat/canboat/commit/f459062e7c012fbdfb47800c9a0bca2144dc47d6))
* **node:** take another NAME when a node on the bus already has ours ([#1285](https://github.com/canboat/canboat/issues/1285)) ([37e4ed5](https://github.com/canboat/canboat/commit/37e4ed5f9083601170fb9ed6d57f18d926568355))
* **reassembly:** don't mix two ISO TP transfers of one device ([#1294](https://github.com/canboat/canboat/issues/1294)) ([87cd3a3](https://github.com/canboat/canboat/commit/87cd3a35b7dc4eabb5aae38366ce16c1bb3fb2b1))
* **reassembly:** drop incomplete fast-packets before their counter is reused ([#1293](https://github.com/canboat/canboat/issues/1293)) ([dd65e6d](https://github.com/canboat/canboat/commit/dd65e6da1dd641e012d5694bd512a39785a14d50))
* **server:** send saved PGN intervals again after a lost connection ([#1302](https://github.com/canboat/canboat/issues/1302)) ([e694dce](https://github.com/canboat/canboat/commit/e694dcea2f396f229b793d9990ae151eda41d5ab))


### Changed

* **device:** set the login password without returning the Device ([#1275](https://github.com/canboat/canboat/issues/1275)) ([b276b60](https://github.com/canboat/canboat/commit/b276b6057221781977bdde31d28aaf209151adf1))

## [10.1.0](https://github.com/canboat/canboat/compare/v10.0.0...v10.1.0) (2026-12-20)


### Added

* **130825:** Mercury Active Trim status, maintenance reset and oil level records ([#1211](https://github.com/canboat/canboat/issues/1211)) ([d7f7b88](https://github.com/canboat/canboat/commit/d7f7b88b583b044615f00be63d7b516f73ad0301))
* **130845:** B&G NAC-3 autopilot settings, non-follow-up steering and the alarm acknowledge command ([#1260](https://github.com/canboat/canboat/issues/1260)) ([5ab7845](https://github.com/canboat/canboat/commit/5ab7845b68a00dd799b314145239dc93cbde519f)), refs [#1234](https://github.com/canboat/canboat/issues/1234)
* **65305:** decode the Sailing Processor Status flags ([#1261](https://github.com/canboat/canboat/issues/1261)) ([f56fff9](https://github.com/canboat/canboat/commit/f56fff994074bd5e03cbc12e69e9763518940afc))
* **database:** name the error value of OFF_ON ([#1250](https://github.com/canboat/canboat/issues/1250)) ([7e3915f](https://github.com/canboat/canboat/commit/7e3915f490c70fd976225a2e9f3dda8b020066ad))


### Fixed

* bring up CAN links when automatic restart is unsupported ([#1248](https://github.com/canboat/canboat/issues/1248)) ([8d1b993](https://github.com/canboat/canboat/commit/8d1b9937b2db91402814bf0afc2507a6833519ca))
* **candump:** preserve the first Navico frame payload ([#1215](https://github.com/canboat/canboat/issues/1215)) ([39b3ec2](https://github.com/canboat/canboat/commit/39b3ec2a6e98b5e772cae8c18085a94ee76ac24d))
* **contract:** detect reordered retained fields ([#1226](https://github.com/canboat/canboat/issues/1226)) ([1f08965](https://github.com/canboat/canboat/commit/1f08965c4918c61bd8ae25f11863027d353eb9e1))
* **contract:** retain non-ordinary lookup identities ([#1214](https://github.com/canboat/canboat/issues/1214)) ([e7751bd](https://github.com/canboat/canboat/commit/e7751bdc849e07b8c9f56673e3e118c016daf4a4))
* **csv:** escape JSON messages and selected values ([#1219](https://github.com/canboat/canboat/issues/1219)) ([0802f76](https://github.com/canboat/canboat/commit/0802f76e3606099bfd16676bbeca45fd1a07585e))
* **database:** mark the Mercury Cruise Control opcode as part of the primary key ([#1253](https://github.com/canboat/canboat/issues/1253)) ([7ef4f9a](https://github.com/canboat/canboat/commit/7ef4f9a569c1ae9aca9f457478963d9c3526fae3))
* **dbc:** retain published signal offsets ([#1217](https://github.com/canboat/canboat/issues/1217)) ([059e76a](https://github.com/canboat/canboat/commit/059e76a0ae1fea20320090704fe917abb153d22a))
* **decode:** preserve the full offset-encoded range ([#1223](https://github.com/canboat/canboat/issues/1223)) ([508520c](https://github.com/canboat/canboat/commit/508520cbd3576c4d3a8551b79eb00e45674bc415))
* **nmea0183:** flag positions without a GNSS fix ([#1229](https://github.com/canboat/canboat/issues/1229)) ([699bd79](https://github.com/canboat/canboat/commit/699bd79159f31b133fcb961e4966a849905380cb))
* **nmea0183:** format coordinates with valid minute fields ([#1224](https://github.com/canboat/canboat/issues/1224)) ([f8b0e63](https://github.com/canboat/canboat/commit/f8b0e63a6673e57f303bcd009b5c3009caad2803))
* **nmea0183:** preserve magnetic course references ([#1227](https://github.com/canboat/canboat/issues/1227)) ([5e275a7](https://github.com/canboat/canboat/commit/5e275a73977f5296fa0070e85c8da328b99756a0))
* **nmea0183:** reserve rate slots only for emitted data ([#1231](https://github.com/canboat/canboat/issues/1231)) ([060b70e](https://github.com/canboat/canboat/commit/060b70ed7f527a732cf8e2e07110fdf2ceb57f3a))
* **nmea0183:** stop reading regular files at EOF ([#1216](https://github.com/canboat/canboat/issues/1216)) ([9bb38c6](https://github.com/canboat/canboat/commit/9bb38c6ca8fc78fbe1b08abcb8c65df49cdadb33))
* **nmea0183:** stop selecting stdin after EOF ([#1228](https://github.com/canboat/canboat/issues/1228)) ([8b18c75](https://github.com/canboat/canboat/commit/8b18c7501496f35ef961491ea0aeec534c952815))
* **nmea0183:** translate GNSS modes into GSA codes ([#1225](https://github.com/canboat/canboat/issues/1225)) ([5533041](https://github.com/canboat/canboat/commit/5533041cca1c564871dbecbbb674cfb4a38eb4c7))
* **pcap:** advance by the captured record length ([#1218](https://github.com/canboat/canboat/issues/1218)) ([5a6d726](https://github.com/canboat/canboat/commit/5a6d726aed04025a8e734c1472feebebbbc13564))
* **pcap:** print candump identifiers without the extended-frame flag ([#1245](https://github.com/canboat/canboat/issues/1245)) ([1aac84f](https://github.com/canboat/canboat/commit/1aac84f7abd331e33e05cefd1062c7f5d053615c))
* **pcap:** read big-endian capture record headers ([#1232](https://github.com/canboat/canboat/issues/1232)) ([55ea6d9](https://github.com/canboat/canboat/commit/55ea6d946cd200aba59465238f4f662ab3c07afe))
* **pcap:** skip CAN error frames in both conversion paths ([#1263](https://github.com/canboat/canboat/issues/1263)) ([8aed3e6](https://github.com/canboat/canboat/commit/8aed3e695f6b8d05ef621ddbabe2dc98e661cfc4))
* **pcap:** skip standard identifiers and round container timestamps ([#1246](https://github.com/canboat/canboat/issues/1246)) ([a813348](https://github.com/canboat/canboat/commit/a813348f9583f81614fc2e4917310d3940e255b1))
* reject PCAP captures with non-SocketCAN link types ([#1247](https://github.com/canboat/canboat/issues/1247)) ([ea03fd1](https://github.com/canboat/canboat/commit/ea03fd1e79fb46920f67f102f82160e9e052bcaa))
* **releases:** report pseudo-PGN contract changes ([#1222](https://github.com/canboat/canboat/issues/1222)) ([724bff3](https://github.com/canboat/canboat/commit/724bff393eba72c399dfcfe8c0a36b41847df034))
* **replay:** flush each frame into output pipes ([#1221](https://github.com/canboat/canboat/issues/1221)) ([bad4b48](https://github.com/canboat/canboat/commit/bad4b4895d4c4e42a3f62fb286808377b43426b9))
* **replay:** keep tests outside trailing-slash build directories ([#1244](https://github.com/canboat/canboat/issues/1244)) ([c0d2741](https://github.com/canboat/canboat/commit/c0d27419e94d137f2662d764fd9366611a3e383d))
* **replay:** scale fractional seconds as milliseconds ([#1220](https://github.com/canboat/canboat/issues/1220)) ([b5f018f](https://github.com/canboat/canboat/commit/b5f018f8c8f3b63b85121bd8ad1cb53a5904d0e8))
* **simnet:** decode bit-field key values in Rust and correct the NAC-3 notes ([#1262](https://github.com/canboat/canboat/issues/1262)) ([b6e41ff](https://github.com/canboat/canboat/commit/b6e41ff2ac74812b4f51ea880dae337914b1aff8))
* **socketcan:** propagate frame write failures ([#1230](https://github.com/canboat/canboat/issues/1230)) ([808aaca](https://github.com/canboat/canboat/commit/808aaca13a6183ff1bfff64a9a5c5a199225fd2c))
* **time:** carry rounded fractions into whole seconds ([#1233](https://github.com/canboat/canboat/issues/1233)) ([1cf6935](https://github.com/canboat/canboat/commit/1cf6935732af14350b1bf43ce4fbfdb9575bc282))

## [10.0.0](https://github.com/canboat/canboat/compare/v9.2.0...v10.0.0) (2026-11-16)


### ⚠ BREAKING CHANGES

* a set-1 record of a nested PGN carries its own "list2" array in JSON, instead of "list2" being a sibling of "list". The XML schema gains RepeatingFieldSet2Parent, and the C Pgn struct and the Rust PgnInfo and DecodedField structs gain a field.
* **json:** DecodedPgn has a new public field, decoded_bits, so code that builds a DecodedPgn with a struct literal must set it. -debug and -empty JSON gain the trailing Reserved/Spare fields and "trailing". Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com> Claude-Session: https://claude.ai/code/session_017gZmLYCr5eSMaAAmZGgARg
* **decode:** leave out a value above RangeMax as out of range ([#1180](https://github.com/canboat/canboat/issues/1180))
* **json:** each 126208 list entry with a value now has a "parameterId" key, the camelCase id of the field of the commanded PGN that the parameter names, between "parameter" and the value. The key is "parameterId" in every JSON key style.
* **decode:** a field that selects its PGN variant and has no lookup is now written as its description (a string, or {"value","name"} with -nv) instead of as a number. In the samples this is about 11,700 messages: 130822 command, 130817 deviceType, 130823 reportType, 130827 messageId, 61184 and 130816 proprietaryId, and Garmin 126720 unknownId1-4. In the Rust library such a field is a FieldValue::Lookup with its description as name, instead of a FieldValue::Integer.
* **decode:** a lookup value the lookup doesn't name and that is not one of the field's sentinels now appears as its number instead of being left out (JSON) or shown as Unknown (text). In the samples this is about 400 messages: 127501 Binary Switch Bank Status indicators of 2 (error), 129540 Range Residual Mode 2, 129038 Nav Status 13, and catch-all Industry Code 6.
* **json:** a NAME (ISO_NAME field, plain or as -nv's "value") and any integer field wider than 53 bits are now written as a JSON string of their digits instead of as a bare number: about 1,100 messages in the samples, mostly 130840's source.
* **database:** 65379 subMode, 65288 alarmPriority, 128776 speedControl and 130829 helm and subHelm are now numbers in JSON ("subMode":0) instead of hex strings ("subMode":"00 00"), and their all-ones value is left out as not available.
* **database:** these lookup values are written with their new names, in JSON and text output alike. A reader that matches on "Auto Turn" for SeaTalk command 17, or on any of the other old names for the renamed codes, needs the new name.
* **json:** JSON output now includes "list":[] / "list2":[] for a PGN with a repeating set and no records (about 6,800 messages in the samples, e.g. 129029 with 0 reference stations and B&G 130824 with no keys), where it used to leave the key out. 129029 and other PGNs with a count of 0 and trailing padding no longer give a list with one empty record ([{}] in JSON, n/a fields in text). DecodedPgn::has_repeating_set is true whenever the PGN defines the set.

### Added

* **127750:** converter status is sent every 1500 ms ([#1185](https://github.com/canboat/canboat/issues/1185)) ([3c70098](https://github.com/canboat/canboat/commit/3c7009811d2fbacbdd4f3d14794d4453be29771a))
* **cli:** filter devices by manufacturer, with an allow or a deny list ([#1179](https://github.com/canboat/canboat/issues/1179)) ([fd96b48](https://github.com/canboat/canboat/commit/fd96b4893a6391e2e0fd361e428116440522f836))
* **database:** define the trailing spare bytes of 130820, 130818 and 262386 ([#1183](https://github.com/canboat/canboat/issues/1183)) ([4ae7204](https://github.com/canboat/canboat/commit/4ae7204ec4a5f5a5e5227c6190a7975eb884c026)), closes [#1169](https://github.com/canboat/canboat/issues/1169)
* **database:** give each lookup name to one code, and check it ([#1161](https://github.com/canboat/canboat/issues/1161)) ([b424570](https://github.com/canboat/canboat/commit/b424570df24942161c166921ecaa19eaef675af6))
* **database:** give six number fields and three bitmaps real types instead of BINARY ([#1175](https://github.com/canboat/canboat/issues/1175)) ([33f4ebd](https://github.com/canboat/canboat/commit/33f4ebd61f394fe7a6dad4f6d2cc6bb5efa156ce))
* **database:** H5000 calibration keys and the 130822 settings dump ([#1196](https://github.com/canboat/canboat/issues/1196)) ([7b4672a](https://github.com/canboat/canboat/commit/7b4672ae71abb407d4f1f5fea569022e0d21e8df)), closes [#1184](https://github.com/canboat/canboat/issues/1184)
* **database:** read the 130827 Furuno NavPilot rudder angle as signed ([#1159](https://github.com/canboat/canboat/issues/1159)) ([4021a37](https://github.com/canboat/canboat/commit/4021a37de5eaeceffb0c1c22a4777bbc44233efb))
* **decode:** leave out a value above RangeMax as out of range ([#1180](https://github.com/canboat/canboat/issues/1180)) ([8d12296](https://github.com/canboat/canboat/commit/8d122968dbc35ff6379a47db6cfcc227c4544bdc))
* **decode:** name a matched field without a lookup by its description ([#1171](https://github.com/canboat/canboat/issues/1171)) ([0a25548](https://github.com/canboat/canboat/commit/0a2554822069e2e557edd7fb0ef79624f1d12c48))
* **decode:** show a lookup value the lookup doesn't name, unless it is a sentinel ([#1170](https://github.com/canboat/canboat/issues/1170)) ([1c2583c](https://github.com/canboat/canboat/commit/1c2583cc9c4a75f7b3f57304fa2e25f90fba1809))
* **json:** name the field a group-function parameter is for, as parameterId ([#1174](https://github.com/canboat/canboat/issues/1174)) ([dd0b84e](https://github.com/canboat/canboat/commit/dd0b84ec54e5950ef20b93a2b1c795ce110c1ce2))
* **json:** under -empty, write the whole message: trailing padding and uncovered bytes ([#1186](https://github.com/canboat/canboat/issues/1186)) ([6ef95c7](https://github.com/canboat/canboat/commit/6ef95c7d22a3f1195d132b05d9154a8bac0b5928))
* **json:** write a NAME and any integer wider than 53 bits as a string of its digits ([#1172](https://github.com/canboat/canboat/issues/1172)) ([9545842](https://github.com/canboat/canboat/commit/9545842f09e362d81cbcb37e5a00d16e187b7606))
* **json:** write a repeating set with no records as [], and a count of 0 as none ([#1163](https://github.com/canboat/canboat/issues/1163)) ([bf96219](https://github.com/canboat/canboat/commit/bf96219d832067b100277bbb5b9a253c1408c8b7))
* **keel:** edit the rarer field attributes in the field editor, and keep them on a type change ([#1207](https://github.com/canboat/canboat/issues/1207)) ([2a42e00](https://github.com/canboat/canboat/commit/2a42e004e01094b25049dddf737277f33c324ff1))
* **keel:** lay out and save nested repeating sets in the editor ([#1204](https://github.com/canboat/canboat/issues/1204)) ([6efe723](https://github.com/canboat/canboat/commit/6efe7234970aeb52c65ca0aa5605c9c5753bb26b))
* nested repeating field sets, and the 130822 table dumps that need them ([#1200](https://github.com/canboat/canboat/issues/1200)) ([071e89f](https://github.com/canboat/canboat/commit/071e89f0b2a8c6e5d44e8f4b5a1e37690ac22d7c))
* **server:** pace device info requests by the answers ([#1208](https://github.com/canboat/canboat/issues/1208)) ([9f4e089](https://github.com/canboat/canboat/commit/9f4e08996b5e4bee599ce205d136d03e782d54e6))
* **victron:** decode VREG AC input and output phase currents ([#1181](https://github.com/canboat/canboat/issues/1181)) ([7cbd7a2](https://github.com/canboat/canboat/commit/7cbd7a2f9d49681657e140537c6c33208d7dd9ac))


### Fixed

* **126208:** take the Industry Code from parameter 1 when parameter 3 is missing ([#1192](https://github.com/canboat/canboat/issues/1192)) ([af1676f](https://github.com/canboat/canboat/commit/af1676ffeaab421109644db2cdeba1d89add65e6))
* **analyzer:** read an unsigned 64-bit field's values as readings, not sentinels ([#1173](https://github.com/canboat/canboat/issues/1173)) ([4d2faf2](https://github.com/canboat/canboat/commit/4d2faf2bc7a0ab99c7042aee366f200f1c2d3e6c))
* **analyzer:** validate address filters ([#1201](https://github.com/canboat/canboat/issues/1201)) ([5fa45f1](https://github.com/canboat/canboat/commit/5fa45f10a29e1572787cd018282dfc1e5e69ba91))
* **analyzer:** validate PGN filter arguments ([#1202](https://github.com/canboat/canboat/issues/1202)) ([36096b2](https://github.com/canboat/canboat/commit/36096b2be5fbbd973b749849e4172ad1c8b55df2))
* **candump:** read candump's pretty lines with a -t timestamp ([#1188](https://github.com/canboat/canboat/issues/1188)) ([41a1512](https://github.com/canboat/canboat/commit/41a1512f49269b5a2e08c4160b382329d92cbaa0))
* **convert:** leave canboat pseudo PGNs out of frame formats ([#1182](https://github.com/canboat/canboat/issues/1182)) ([d22e666](https://github.com/canboat/canboat/commit/d22e666e69efa85128b9e991704a99f735f98c49))
* **convert:** write gateway pseudo PGNs and short single frames back as read ([#1166](https://github.com/canboat/canboat/issues/1166)) ([9d46edc](https://github.com/canboat/canboat/commit/9d46edca59c048baa5e2ea95c28501e6fa85ed48)), closes [#1152](https://github.com/canboat/canboat/issues/1152)
* **convert:** write whole messages to n2k-ascii and actisense-ebl ([#1189](https://github.com/canboat/canboat/issues/1189)) ([fd1ce90](https://github.com/canboat/canboat/commit/fd1ce909cb5512ac3513644ea5286ddc50452ba4))
* **database:** derive 130818 Furuno air pressure offset's range instead of authoring ±99.9 Pa ([#1160](https://github.com/canboat/canboat/issues/1160)) ([ad1d2fa](https://github.com/canboat/canboat/commit/ad1d2fa55ed57f80e851569ee9f5dfce22212db5))
* **encode:** read an INDIRECT_LOOKUP given by name ([#1165](https://github.com/canboat/canboat/issues/1165)) ([68c9732](https://github.com/canboat/canboat/commit/68c9732234c336c637dfe00739ec3d459ba248ad)), closes [#1155](https://github.com/canboat/canboat/issues/1155)
* **json:** a lookup entry named by digits encodes as that entry ([#1191](https://github.com/canboat/canboat/issues/1191)) ([1952e87](https://github.com/canboat/canboat/commit/1952e87aa0d0189b4b8a6f19f6da9ea2c8ba027e))
* **keel:** keep every field attribute when the editor rewrites a PGN ([#1205](https://github.com/canboat/canboat/issues/1205)) ([e885147](https://github.com/canboat/canboat/commit/e885147b016bf4c496778af67a517288a9d223af))
* **n2kd:** close stream clients when a shutdown-aware server stops ([#1193](https://github.com/canboat/canboat/issues/1193)) ([27f3fef](https://github.com/canboat/canboat/commit/27f3fef69bcb27d730435bb7d15e4a5fafb248cc))
* refuse partial or out-of-range numbers on the command line ([#1206](https://github.com/canboat/canboat/issues/1206)) ([6ce848c](https://github.com/canboat/canboat/commit/6ce848c6048ae81414c90dd3cee57699f98c6738))
* **schema:** SchemaVersion 2.9.0, for the RepeatingFieldSet2Parent element ([#1235](https://github.com/canboat/canboat/issues/1235)) ([d2e6d28](https://github.com/canboat/canboat/commit/d2e6d28d4e304a7454615740bafed110ff54d0ea))

## [9.2.0](https://github.com/canboat/canboat/compare/v9.1.0...v9.2.0) (2026-11-04)


### Added

* **127252:** Heave Delay and Delay Source ([#1118](https://github.com/canboat/canboat/issues/1118)) ([2f64377](https://github.com/canboat/canboat/commit/2f64377289281915ad0b98adeadb57ca0855aa8e))
* **130845:** the Furuno satellite azimuth is unsigned, 0 to 2π ([#1115](https://github.com/canboat/canboat/issues/1115)) ([437fca0](https://github.com/canboat/canboat/commit/437fca0679e074437d8029a936adcdd94ca63c69)), closes [#1113](https://github.com/canboat/canboat/issues/1113)
* **130850:** name the catch-all's event type and event bytes ([#1117](https://github.com/canboat/canboat/issues/1117)) ([b84095c](https://github.com/canboat/canboat/commit/b84095c2ec98df0f160224a4fd317c84b84dc538)), closes [#1112](https://github.com/canboat/canboat/issues/1112)
* **cli:** --nv and --no-nv on both convert and server ([#1136](https://github.com/canboat/canboat/issues/1136)) ([351bc58](https://github.com/canboat/canboat/commit/351bc58479c41b60badf5a70f60c3e96e9f80bed))
* **czone:** decode output status in BEP PGNs 130817, 130822 and 130825 ([#1128](https://github.com/canboat/canboat/issues/1128)) ([7ee2f6b](https://github.com/canboat/canboat/commit/7ee2f6bc0c9518c6998e682ef0e992c901ea7a25))
* **encode:** encode what the decoder reads: trailing data, catch-all targets, repeating-set parameters ([#1135](https://github.com/canboat/canboat/issues/1135)) ([a613eeb](https://github.com/canboat/canboat/commit/a613eeb9997f69b563cb3c59e6905f3469882492))
* **ngt1:** --pcode to read and set the NGT-1's P-Code output per port ([#1109](https://github.com/canboat/canboat/issues/1109)) ([47cda9d](https://github.com/canboat/canboat/commit/47cda9dd4ab6f4b45b05ceb23d32f4f702b5f4f3))


### Fixed

* **130824:** name the b&g keys as the navico firmware does ([#1140](https://github.com/canboat/canboat/issues/1140)) ([38fdc68](https://github.com/canboat/canboat/commit/38fdc68629fb5bf8912cb54066b8a11432b8b600))
* **decode:** read a BINARY field that starts mid-byte as its value ([#1145](https://github.com/canboat/canboat/issues/1145)) ([8415d72](https://github.com/canboat/canboat/commit/8415d728823d40e394c538cbcbb9396b8fad243d))
* **encode:** write a key/value record's value with the type its key gives it ([#1137](https://github.com/canboat/canboat/issues/1137)) ([76c6204](https://github.com/canboat/canboat/commit/76c6204514125dc153592018651697743c911df2))
* **encode:** write an unset Binary field over its whole width ([#1130](https://github.com/canboat/canboat/issues/1130)) ([2970e0b](https://github.com/canboat/canboat/commit/2970e0b0b9c2f2a37234f49e74e0450342a549a0)), closes [#1121](https://github.com/canboat/canboat/issues/1121)
* **json_input:** a catch-all record encodes back under its own PGN ([#1138](https://github.com/canboat/canboat/issues/1138)) ([04369c7](https://github.com/canboat/canboat/commit/04369c70ff7e33f8547c1fff9444c892b78033b2))
* **json_input:** a count canboat decoded as unknown encodes back as unknown ([#1139](https://github.com/canboat/canboat/issues/1139)) ([59bf116](https://github.com/canboat/canboat/commit/59bf116e46da39d23a083d836ab9f30d4a6ac34d))
* **json_input:** read Reserved and Spare hex back, and set the field named ([#1116](https://github.com/canboat/canboat/issues/1116)) ([752d81d](https://github.com/canboat/canboat/commit/752d81d394f6b3ac2c36c7ba53858d1fa6ec27b7))
* **json:** write a bitlookup with no bits set as [], not leave it out ([#1148](https://github.com/canboat/canboat/issues/1148)) ([0702e70](https://github.com/canboat/canboat/commit/0702e707c9477ecb0cbdb2e16fc1e901e185eb0f))
* **make:** rebuild the analyzer after keel regenerates its tables ([#1119](https://github.com/canboat/canboat/issues/1119)) ([b2785af](https://github.com/canboat/canboat/commit/b2785af369ec9a06b57f1ce95bd6f5da5ee957f9))
* **ngt1:** read the operating mode, and set it only when it differs ([#1134](https://github.com/canboat/canboat/issues/1134)) ([9824f19](https://github.com/canboat/canboat/commit/9824f19a3a098192cd6550d050eebcacb0887e92))

## [9.1.0](https://github.com/canboat/canboat/compare/v9.0.0...v9.1.0) (2026-10-28)


### Added

* **129808:** pick the distress definitions by DSC Format and Category ([#1103](https://github.com/canboat/canboat/issues/1103)) ([86121c1](https://github.com/canboat/canboat/commit/86121c187e5d3236ac3b750c8984ddfead3268ec))
* **65294:** BEP Marine 65294 carries a display brightness ([#1092](https://github.com/canboat/canboat/issues/1092)) ([52104bd](https://github.com/canboat/canboat/commit/52104bd07c3bede719af24cb8c5d4494df39c1f0))
* **decode:** drop the 0 a DSC call adds after an MMSI, keep a geographical area's ([#1100](https://github.com/canboat/canboat/issues/1100)) ([e3b0e18](https://github.com/canboat/canboat/commit/e3b0e18a3eaa6f24242b49adfd9043767a5dd373))
* **quirk:** mcu006, drive a TimeZero MFD as a Furuno MCU-006 remote ([#1091](https://github.com/canboat/canboat/issues/1091)) ([c5a1d1e](https://github.com/canboat/canboat/commit/c5a1d1e186e034358af0bf0803385124343a463b))
* **server:** advertise over mDNS as _canboat._tcp ([#1094](https://github.com/canboat/canboat/issues/1094)) ([d10b2ba](https://github.com/canboat/canboat/commit/d10b2bac3afaa2dcf4503708a89bdaba64bddbf2))


### Fixed

* **analyzer:** name a matched lookup field by its lookup, as Rust does ([#1097](https://github.com/canboat/canboat/issues/1097)) ([32ad3fe](https://github.com/canboat/canboat/commit/32ad3feeb4ead0abbc98c7c1404ecea85ec7e7a3)), closes [#1083](https://github.com/canboat/canboat/issues/1083)
* **analyzer:** no signed overflow walking a 64-bit BITLOOKUP ([#1095](https://github.com/canboat/canboat/issues/1095)) ([77373f4](https://github.com/canboat/canboat/commit/77373f4b73f565daa31f222f4f8f1b58cd421d5c))
* **analyzer:** stamp receive time on a record without a timestamp ([#1102](https://github.com/canboat/canboat/issues/1102)) ([5a988b4](https://github.com/canboat/canboat/commit/5a988b4530d07f6f690e89745402e994fdb3bceb)), closes [#1084](https://github.com/canboat/canboat/issues/1084)
* **decode:** leave out a fixed-width field the payload ends inside ([#1108](https://github.com/canboat/canboat/issues/1108)) ([2845318](https://github.com/canboat/canboat/commit/2845318da293cc4d6f3e0361be76a8339d187b10))
* **decode:** print a PGN field as sent, as C does ([#1107](https://github.com/canboat/canboat/issues/1107)) ([ffe95aa](https://github.com/canboat/canboat/commit/ffe95aa1313f82a25b9d0355d5839f524de23b08)), closes [#1104](https://github.com/canboat/canboat/issues/1104)
* **encode:** write a DECIMAL as digit pairs, not a binary number ([#1096](https://github.com/canboat/canboat/issues/1096)) ([e69b504](https://github.com/canboat/canboat/commit/e69b504e05cc6ffd91daf26b5d9399aedb417c9e))
* **usb:** say what to try when an FTDI control request stalls ([#1098](https://github.com/canboat/canboat/issues/1098)) ([053ca21](https://github.com/canboat/canboat/commit/053ca211577c26e00a7910f04c2cbd6be3509311)), closes [#1085](https://github.com/canboat/canboat/issues/1085)

## [9.0.0](https://github.com/canboat/canboat/compare/v8.3.0...v9.0.0) (2026-10-19)


### ⚠ BREAKING CHANGES

* BridgeConfig names its gateway in one field, device: Option<Device>, in place of actisense, aos, ikonvert, maretron, socketcan, canalyst, canalyst_channel, usb_can_a and gateway, and of the settings that went with them (baud, ngt1_mode, socketcan_*, maretron_password, ikonvert_*, ignore_checksum, the node's address and ISO NAME, pgn_lists, learn_tx_pgns): those are Device's now. bridge::Gateway and bridge::GatewayKind are gone; bridge::Kind and bridge::Device stand in. The Supervisor type is gone too: a Device with reconnect(true) is the supervised handle.
* --kind ikonvert tcp://host connects to port 2000, the NavLink2's, instead of 6001; give the port for anything else, such as a ser2net bridge.
* InputFormat has a new variant, Mxpgn; a match on it needs an arm for it.
* An option given for a gateway that does not take it is now an error, where it used to be ignored.
* the Rust InputFormat::Chetco variant is now InputFormat::SeaSmart.
* **ngt1:** `canboat::codec::ngt1::Config` has a new public field, `operating_mode`; build it with `..Default::default()`.
* **decode:** EncodeError is #[non_exhaustive] and has a new ProprietaryHeader variant; an exhaustive match on it needs a wildcard arm. PgnBuilder::build refuses a 126208 Read/Write Fields whose Manufacturer Code / Industry Code header does not match its commanded PGN.
* **node:** canboat::device::heartbeat_frame returns Result<Frame, EncodeError> instead of Frame.
* **encode:** `push(field, <integer>)` on a scaled field now means a value in the field's unit, not raw wire bits; use `Raw(n)` for those. `From<u64> for EncodeValue` is removed; use `Raw(n)` or a `Name`.
* **encode:** EncodeError::ValueOutOfRange has a new field, range, and encoding a number outside its field's range is now an error.
* JSON TIME and DURATION values are numbers of seconds instead of HH:MM:SS strings, and -nv's value is seconds instead of the wire count.
* consumers of `-si` / `--units si` output receive these fields in SI units: engine speed in Hz rather than rpm, fuel volumes in m3 and fuel rates in m3/s, and so on.
* consumers of `-si` / `--units si` output receive percentage fields as ratios, 1/100 of the previous value.

### Added

* --protocol nmea2000|j1939, and a J1939 SocketCAN node ([#942](https://github.com/canboat/canboat/issues/942)) ([2353d83](https://github.com/canboat/canboat/commit/2353d83ce4d7176706996a61b28d2d03845a3c12))
* --kind actisense --data-format mxpgn, $MXPGN in Actisense's byte order ([#1058](https://github.com/canboat/canboat/issues/1058)) ([90138d9](https://github.com/canboat/canboat/commit/90138d9c99722f6e468d1b447f3b049ffb8ea1a2))
* --kind ikonvert reads a NavLink2's UDP output; port 2000 by default ([#1054](https://github.com/canboat/canboat/issues/1054)) ([36ff977](https://github.com/canboat/canboat/commit/36ff977f1faf6257de53887ff4298f4fe312780b))
* --kind seasmart, a read/write $PCDIN gateway, convert --to seasmart and --ignore-checksum ([#1052](https://github.com/canboat/canboat/issues/1052)) ([0c2c15a](https://github.com/canboat/canboat/commit/0c2c15a84b118ad4b084a60e2984bd8554407528))
* **airmar:** add DST200 Master Reset and Reset EEPROM, decode all POST results ([#934](https://github.com/canboat/canboat/issues/934)) ([755e31e](https://github.com/canboat/canboat/commit/755e31e341ae544304b6a2d74e758ba8f83b86a5))
* call the $PCDIN format SEASMART, after the protocol; CHETCO stays as the old name ([#1042](https://github.com/canboat/canboat/issues/1042)) ([533206b](https://github.com/canboat/canboat/commit/533206b15f7ed8d81625bb583ee1cddbfacd7e03))
* candump and PLAIN gateways over TCP, with canboat's node on candump if asked ([#1075](https://github.com/canboat/canboat/issues/1075)) ([b1a2ea8](https://github.com/canboat/canboat/commit/b1a2ea878c48db6d38bd53ce36b2dd28df03b8d3))
* **codec:** add the ISO TP sender to the crate API ([#953](https://github.com/canboat/canboat/issues/953)) ([e8c9c9f](https://github.com/canboat/canboat/commit/e8c9c9f2c5a9519ca4897cfab00abe378d7b45cd))
* **convert:** read candump's Angstrom style (&lt;0x…&gt; [8] …) ([#1031](https://github.com/canboat/canboat/issues/1031)) ([d664cf2](https://github.com/canboat/canboat/commit/d664cf278b5aba6c4b578298b8475247b1d56172))
* **db:** drop day/night mode from the SimNet backlight lookup, and document its scale ([#971](https://github.com/canboat/canboat/issues/971)) ([842aecb](https://github.com/canboat/canboat/commit/842aecb99de7eb28f968dd97ae181e66b83295d6))
* decode percentages as ratios in SI units ([#959](https://github.com/canboat/canboat/issues/959)) ([3993b54](https://github.com/canboat/canboat/commit/3993b54c7e7dad775c89de73a85bd3c1a1a03486))
* decode Quick PCS as a third protocol (--protocol quick) ([#955](https://github.com/canboat/canboat/issues/955)) ([43ce93c](https://github.com/canboat/canboat/commit/43ce93c5d522dbf1d9bacfc42b909095cacf60bd))
* **device:** never send application frames from the null address ([#979](https://github.com/canboat/canboat/issues/979)) ([85707d5](https://github.com/canboat/canboat/commit/85707d56ef6f28216143b2c1d6ab3353bc305f17))
* docs/canboat-pseudo.json, canboat's pseudo-PGNs in a document of their own ([#1053](https://github.com/canboat/canboat/issues/1053)) ([ab0d90c](https://github.com/canboat/canboat/commit/ab0d90c2f1895ce2f72e72fe2e3c03f876e71332))
* **docs:** publish the J1939 database as canboat-j1939.{xml,json,html} ([#943](https://github.com/canboat/canboat/issues/943)) ([230fa10](https://github.com/canboat/canboat/commit/230fa10db4c7c08f80d34005801fb7aa9671265f))
* **encode:** an integer is a value in the field's unit; Raw for wire bits ([#982](https://github.com/canboat/canboat/issues/982)) ([b0b004a](https://github.com/canboat/canboat/commit/b0b004acebe02a2d389258aada8adc4b7a7913e7)), closes [#981](https://github.com/canboat/canboat/issues/981)
* every network gateway in canboat server, and UDP transmit ([#1041](https://github.com/canboat/canboat/issues/1041)) ([d2db443](https://github.com/canboat/canboat/commit/d2db44390cfc7bf64399cf16cdf797827630659d))
* give TIME and DURATION fields as seconds in JSON ([#967](https://github.com/canboat/canboat/issues/967)) ([0447361](https://github.com/canboat/canboat/commit/044736146b42b9ea2fcbd324ce995de99d677ffe))
* **interface:** read and write a YDNU-02 over its serial port ([#1004](https://github.com/canboat/canboat/issues/1004)) ([6c39867](https://github.com/canboat/canboat/commit/6c3986713c292a8cf61925f26085c399b01dfbe8))
* **j1939:** add SPN as a field attribute, and decode DM1 per J1939-73 ([#949](https://github.com/canboat/canboat/issues/949)) ([f014e1f](https://github.com/canboat/canboat/commit/f014e1fbb039a84b43e1830dd3921abd2a89d436))
* **j1939:** correct percent torque and 16-bit temperature scaling ([#946](https://github.com/canboat/canboat/issues/946)) ([8838f6d](https://github.com/canboat/canboat/commit/8838f6dcb52873b5bca78fe3b04239e6b8d35b13))
* **j1939:** decode the transmission gears as raw - 125, not as a signed byte ([#987](https://github.com/canboat/canboat/issues/987)) ([73aafed](https://github.com/canboat/canboat/commit/73aafed8724de4111543c94dfd12bbf5e3d9d0ec))
* **j1939:** engine fluid pressures, fuel level, and catch-alls for every PGN range ([#947](https://github.com/canboat/canboat/issues/947)) ([460de58](https://github.com/canboat/canboat/commit/460de5828236bb9cc85afa73b3c688435238b4e0))
* **j1939:** exact temperatures, as an offset can have a fraction ([#989](https://github.com/canboat/canboat/issues/989)) ([415dec5](https://github.com/canboat/canboat/commit/415dec524e1e56da7ae693b7b5971d743f676127))
* **j1939:** join a DTC's split SPN and name it from a generated SPN lookup ([#951](https://github.com/canboat/canboat/issues/951)) ([4a47380](https://github.com/canboat/canboat/commit/4a473802c89c86e9c0101b5a67afde365b4ff535))
* **j1939:** send long messages over ISO TP from the SocketCAN gateway ([#948](https://github.com/canboat/canboat/issues/948)) ([851f557](https://github.com/canboat/canboat/commit/851f557f2934ce3c18afb569fd7fc174a46deed5))
* **j1939:** use SI units and add the two missing offsets ([#950](https://github.com/canboat/canboat/issues/950)) ([18ef975](https://github.com/canboat/canboat/commit/18ef9754c8ed7f445084437d71d3833fdcb4e86b))
* **keel:** edit J1939 definitions in the editor, and --protocol, --help, --version ([#954](https://github.com/canboat/canboat/issues/954)) ([4c7e152](https://github.com/canboat/canboat/commit/4c7e15280404ad612c11cdd6721049467c6dd8b2))
* **miniplex:** read its Address Claims and Product Information, and ask for them ([#1055](https://github.com/canboat/canboat/issues/1055)) ([486ed20](https://github.com/canboat/canboat/commit/486ed2073475c4b897db7feda445e109b88482ca))
* name the protocol in the analyzer JSON banner ([#945](https://github.com/canboat/canboat/issues/945)) ([124bd31](https://github.com/canboat/canboat/commit/124bd3102da7812694fc7991b5c2093ffa1d629a))
* **ngt1:** handle the gateway's Startup status, Error report, Negative Ack and Product Info ([#1022](https://github.com/canboat/canboat/issues/1022)) ([a3acaab](https://github.com/canboat/canboat/commit/a3acaab6c834520d8e34a50e6e7223a7204fc478)), closes [#1012](https://github.com/canboat/canboat/issues/1012)
* **ngt1:** read the transmit PGN list in Format 2, and drop the keepalive ([#1029](https://github.com/canboat/canboat/issues/1029)) ([3163036](https://github.com/canboat/canboat/commit/3163036a15d45003703e87b59efbb1c2923db6fc))
* **ngt1:** recognise the AOS simulator and be the node on it ([#1036](https://github.com/canboat/canboat/issues/1036)) ([9d386e6](https://github.com/canboat/canboat/commit/9d386e6cc099974e5b6733e5445cc3cb404eb6d5))
* **ngt1:** the startup sequence is Set Operating Mode, NGT Transfer Rx All Mode ([#1021](https://github.com/canboat/canboat/issues/1021)) ([89e7934](https://github.com/canboat/canboat/commit/89e7934c2be4e6eae2963687daaa56200c29488d))
* **ngt1:** warn when sending a PGN the gateway's transmit list lacks ([#1072](https://github.com/canboat/canboat/issues/1072)) ([1f5ada6](https://github.com/canboat/canboat/commit/1f5ada6fc5b152611727f7c484dcaa4ff977955b))
* one public way to open any gateway, bus::Device, with --help written from bus::Kind ([#1071](https://github.com/canboat/canboat/issues/1071)) ([8f8a17e](https://github.com/canboat/canboat/commit/8f8a17e5a929c7c30481879d77c3330b269024e6))
* one set of gateway options for canboat interface and canboat server ([#1044](https://github.com/canboat/canboat/issues/1044)) ([e6ed86b](https://github.com/canboat/canboat/commit/e6ed86ba8ca938172a195164571540a1280b551d))
* present volume, flow, rotation and other non-SI units in SI ([#960](https://github.com/canboat/canboat/issues/960)) ([08d8935](https://github.com/canboat/canboat/commit/08d8935c56ef51d75706b543e74b9c4842b7be11))
* raw CAN frames to and from the gateways that pass them, with no NMEA 2000 in between ([#1066](https://github.com/canboat/canboat/issues/1066)) ([ce7b5f9](https://github.com/canboat/canboat/commit/ce7b5f982cc71b5327464cfa415aab2a85e3b812))
* read and write Actisense BST-95 raw CAN frames (PRO-NDC-1E2K / W2K-1 CAN Actisense mode) ([#1027](https://github.com/canboat/canboat/issues/1027)) ([d7660eb](https://github.com/canboat/canboat/commit/d7660ebbb739680fb70f7700aa5101047fecb122))
* read and write Actisense BST-D0 (W2K-1 / PRO-NDC-1E2K in Actisense mode) ([#999](https://github.com/canboat/canboat/issues/999)) ([6f6dc60](https://github.com/canboat/canboat/commit/6f6dc60987acf243241ba10a85d67ebb587b1783))
* read and write ShipModul $MXPGN, and --kind miniplex ([#1050](https://github.com/canboat/canboat/issues/1050)) ([d2ee3ce](https://github.com/canboat/canboat/commit/d2ee3ce916c2462258c50483c10bc59a8b474089))
* run the Waveshare USB-CAN-B (CANalyst-II) as a full NMEA 2000 node ([#1032](https://github.com/canboat/canboat/issues/1032)) ([5b9da10](https://github.com/canboat/canboat/commit/5b9da10c8249ea949ad84ea0f6948b7cbd69ba84))
* send J1939 ISO TP through the raw-frame gateways: YDWG, BST-95 and candump ([#1077](https://github.com/canboat/canboat/issues/1077)) ([86c0374](https://github.com/canboat/canboat/commit/86c037490061f76ee41307bacf32bacade8251d8))
* **server:** play a capture as a live bus (--replay) ([#968](https://github.com/canboat/canboat/issues/968)) ([cab2166](https://github.com/canboat/canboat/commit/cab2166bf094da78c15654c33eeed88cc8dfce24))
* the Waveshare USB-CAN-A, with canboat as a full node on it ([#1049](https://github.com/canboat/canboat/issues/1049)) ([a4b36e2](https://github.com/canboat/canboat/commit/a4b36e23afaeaa11c0bebd48447e808ff5de4ffc))


### Fixed

* **126993:** advertise the heartbeat interval in milliseconds ([#1003](https://github.com/canboat/canboat/issues/1003)) ([9485e5a](https://github.com/canboat/canboat/commit/9485e5aa1eed340074da8feb853287647cb55753))
* **actisense-serial:** stop re-sending the operating mode every 20 s ([#1033](https://github.com/canboat/canboat/issues/1033)) ([407253d](https://github.com/canboat/canboat/commit/407253d8d5cd82d54cc3a1925a532faf6e4fc714))
* **analyzer:** bound extractNumber() to 64 bits and define its outputs on every path ([#1025](https://github.com/canboat/canboat/issues/1025)) ([b5bed61](https://github.com/canboat/canboat/commit/b5bed61f1456428157b8636173432ce56397ac96))
* **analyzer:** bound the field-name copy in printFields, a 60-byte stack buffer ([#1062](https://github.com/canboat/canboat/issues/1062)) ([ffc3af1](https://github.com/canboat/canboat/commit/ffc3af131c678e4705ce08b547eb18afc7200dd2))
* **analyzer:** reject PLAIN lines with fewer data bytes than declared ([#1024](https://github.com/canboat/canboat/issues/1024)) ([b0a61ff](https://github.com/canboat/canboat/commit/b0a61ff1658d1077c44e03f0e643a37e4a051a3e))
* **analyzer:** take a field's offset off rangeMax before counting its sentinels ([#985](https://github.com/canboat/canboat/issues/985)) ([1323d68](https://github.com/canboat/canboat/commit/1323d6888e6cf58d48402d3bb518c4bf8f3e922b))
* **analyzer:** undefined behaviour in DM/DMS degrees, repeat counts and UTF-16 reads ([#1043](https://github.com/canboat/canboat/issues/1043)) ([90649a2](https://github.com/canboat/canboat/commit/90649a2753dc8037ed004d7c5eefb91213d58bef)), closes [#1037](https://github.com/canboat/canboat/issues/1037)
* **db:** a signed field's range reaches the full negative end of its bits ([#986](https://github.com/canboat/canboat/issues/986)) ([473aece](https://github.com/canboat/canboat/commit/473aecede22ad3b3db1a3c05e8bc5e2d91ecc800))
* **decode:** a signed value below the field's RangeMin is out of range ([#988](https://github.com/canboat/canboat/issues/988)) ([fb41283](https://github.com/canboat/canboat/commit/fb41283ac943d3e3863c5b6a7fc640c32c882314)), closes [#983](https://github.com/canboat/canboat/issues/983)
* **decode:** apply unit conversions to FLOAT fields, and treat NaN as not available ([#961](https://github.com/canboat/canboat/issues/961)) ([3162cde](https://github.com/canboat/canboat/commit/3162cde133a50f8f4b0fb5108aac349d93e18fb4))
* **decode:** honour top-of-range sentinels in dynamic field values ([#966](https://github.com/canboat/canboat/issues/966)) ([a1ca661](https://github.com/canboat/canboat/commit/a1ca6618101009a2aeaece1a338ad5299b635c55)), closes [#964](https://github.com/canboat/canboat/issues/964)
* **decode:** read the 126208 Read/Write Fields header only for a proprietary PGN ([#1006](https://github.com/canboat/canboat/issues/1006)) ([32e32f6](https://github.com/canboat/canboat/commit/32e32f6e97c666737aadcc42862db22b47b51987))
* **decode:** treat a DECIMAL with a non-digit-pair byte or cut short as not available ([#974](https://github.com/canboat/canboat/issues/974)) ([d1e5b87](https://github.com/canboat/canboat/commit/d1e5b873a2f2d2258593e2ca079a9422e7b58b9f))
* **decode:** treat MMSI 0 as not available ([#958](https://github.com/canboat/canboat/issues/958)) ([c775f1a](https://github.com/canboat/canboat/commit/c775f1afd4c5c8c456dba934abacf6b7fb5749b9))
* **ebl:** read .ebl files as the Actisense SDK specifies them ([#1023](https://github.com/canboat/canboat/issues/1023)) ([eed68f0](https://github.com/canboat/canboat/commit/eed68f02896bf366d2ec4aaf2977bec9b88c9dc5)), closes [#1013](https://github.com/canboat/canboat/issues/1013)
* **encode:** end a STRING_LZ with a NUL, and shorten too-long strings ([#956](https://github.com/canboat/canboat/issues/956)) ([6a022a6](https://github.com/canboat/canboat/commit/6a022a6c5d34bdde32cf9265aeca430eb3a7284a))
* **encode:** pad fixed-width AIS text with @, not 0xff ([#980](https://github.com/canboat/canboat/issues/980)) ([083fbf8](https://github.com/canboat/canboat/commit/083fbf8262217dc0afeca095f1fb0155cd8d1023)), closes [#976](https://github.com/canboat/canboat/issues/976)
* **encode:** refuse a number outside its field's range instead of wrapping it ([#975](https://github.com/canboat/canboat/issues/975)) ([7a0fa6c](https://github.com/canboat/canboat/commit/7a0fa6cc030b58d4b6cb8a1dc32d16f24ffba70c)), closes [#970](https://github.com/canboat/canboat/issues/970)
* gateway reconnects, YD midnight dates and transmit echoes ([#1040](https://github.com/canboat/canboat/issues/1040)) ([21c9c2d](https://github.com/canboat/canboat/commit/21c9c2d17d58e0208bb70691544f8663f2a6f800))
* interface exits 1 when its gateway goes away; sum up lost fast-packets ([#1051](https://github.com/canboat/canboat/issues/1051)) ([f3bc994](https://github.com/canboat/canboat/commit/f3bc994adf49ebd244a12cf8711a7278d733e7b7))
* J1939 AC reactive power: power factor offset -1, and 32-bit reactive power on 65006/65009 ([#1079](https://github.com/canboat/canboat/issues/1079)) ([64cd7d0](https://github.com/canboat/canboat/commit/64cd7d0364bedd05b1d3b4a38e9200cfd6b7308f)), closes [#1076](https://github.com/canboat/canboat/issues/1076)
* **j1939:** frame data page 1 PGNs as ISO TP, not fast-packet ([#941](https://github.com/canboat/canboat/issues/941)) ([f02cf7b](https://github.com/canboat/canboat/commit/f02cf7bb21594be405117d01283b571e02618b9a))
* **j1939:** stop inventing a manufacturer header on catch-all PGNs ([#940](https://github.com/canboat/canboat/issues/940)) ([b09dd1e](https://github.com/canboat/canboat/commit/b09dd1e17b27fb07905052ba69ae08da7f9c0e28))
* **json:** write a DECIMAL as a JSON string ([#957](https://github.com/canboat/canboat/issues/957)) ([819b143](https://github.com/canboat/canboat/commit/819b1430e545a2a0c05eff80d1286b16f43abc14))
* match 126208 parameters past 126720's catch-all, as the C does ([#1074](https://github.com/canboat/canboat/issues/1074)) ([da6a7ca](https://github.com/canboat/canboat/commit/da6a7cafc417cfa4348f4ed5f71628184c4f0cf4))
* **ngt1:** hold frames for the bus until Set Operating Mode has settled ([#1034](https://github.com/canboat/canboat/issues/1034)) ([7ea9804](https://github.com/canboat/canboat/commit/7ea9804479c3106e314ba28309779d02b77e2c44))
* **node:** refuse a heartbeat interval PGN 126993 cannot carry ([#1005](https://github.com/canboat/canboat/issues/1005)) ([a083237](https://github.com/canboat/canboat/commit/a083237707094703aeeeaca7bb4833280f992999))
* print enough decimals for any resolution, worked out once per field ([#972](https://github.com/canboat/canboat/issues/972)) ([31cf45f](https://github.com/canboat/canboat/commit/31cf45f9d06af459d35c8e59838c1edab855c3e3)), closes [#969](https://github.com/canboat/canboat/issues/969)
* reject YDWG-02 lines with more than 8 data bytes ([#1030](https://github.com/canboat/canboat/issues/1030)) ([02751e7](https://github.com/canboat/canboat/commit/02751e715cd0f2aadc7da2d6bad2f9d5cd124a95))
* **rust:** apply the unit system to dynamic field values ([#936](https://github.com/canboat/canboat/issues/936)) ([c73e25f](https://github.com/canboat/canboat/commit/c73e25fb894b2739e3a1f03780c783ef8cc37f32))
* **rust:** print as many decimals as the resolution needs, like canboat C ([#963](https://github.com/canboat/canboat/issues/963)) ([af6ff4c](https://github.com/canboat/canboat/commit/af6ff4c33f6d077d0b678bfa63cb9746bd9a522d))
* say a gateway timed out when its keepalive gives up, and sum up on a signal stop ([#1064](https://github.com/canboat/canboat/issues/1064)) ([7ac57fd](https://github.com/canboat/canboat/commit/7ac57fdbb37962720c95143570314758bb24fc3a))
* **scripts:** make check-public-api.sh run again, and run it in CI and rust-precommit ([#939](https://github.com/canboat/canboat/issues/939)) ([6f169ee](https://github.com/canboat/canboat/commit/6f169eea32a6a7cab48a4355d2f4f70a90a0a74e))
* **server:** read Acknowledge fields only from a 126208 Acknowledge ([#1048](https://github.com/canboat/canboat/issues/1048)) ([5bf0da4](https://github.com/canboat/canboat/commit/5bf0da42c6381e548aa0c6623e6e1fb12c804456)), closes [#1045](https://github.com/canboat/canboat/issues/1045)
* **socketcan:** derive the NAME's unique number as canboatjs does ([#978](https://github.com/canboat/canboat/issues/978)) ([195ca85](https://github.com/canboat/canboat/commit/195ca8581d645b84705abf5f890c878df3dfeeb7))
* write each message as it comes from a live input, as the C programs do ([#1078](https://github.com/canboat/canboat/issues/1078)) ([7b57054](https://github.com/canboat/canboat/commit/7b57054324b57fcac5ae56e12133979b2d651998))
* write N2K ASCII header fields as five hex digits, as a W2K-2 needs ([#1057](https://github.com/canboat/canboat/issues/1057)) ([b40e31c](https://github.com/canboat/canboat/commit/b40e31cd3143a82baa9b2b73315e428a65e36530))


### Changed

* **keel:** name PGN table entries instead of numbering them ([#937](https://github.com/canboat/canboat/issues/937)) ([d35431c](https://github.com/canboat/canboat/commit/d35431c1bcf4f1f5d59baa3254c875ae3099b81e))

## [8.3.0](https://github.com/canboat/canboat/compare/v8.2.1...v8.3.0) (2026-09-25)


### Added

* **fusion:** decode 130820 System Capabilities (message id 32829) ([#912](https://github.com/canboat/canboat/issues/912)) ([dc47d01](https://github.com/canboat/canboat/commit/dc47d01f66f81cf2c536f61ba6bb606624ada8ea))
* **fusion:** decode capability bitfields ([#909](https://github.com/canboat/canboat/issues/909)) ([130b915](https://github.com/canboat/canboat/commit/130b91534a3b8bf30b1abf54285d270d11c9b648))
* **fusion:** decode menu locking and state ([#911](https://github.com/canboat/canboat/issues/911)) ([93ee824](https://github.com/canboat/canboat/commit/93ee8247b5d928bb2adc6c7d72f3f19e34f21881))
* **fusion:** document Tone EQ semantics ([#910](https://github.com/canboat/canboat/issues/910)) ([90c7d31](https://github.com/canboat/canboat/commit/90c7d31686aaf03b220d208360d7fab67a940727))
* **ikonvert:** refuse PGNs that are not on the named transmit list ([#924](https://github.com/canboat/canboat/issues/924)) ([a64c65c](https://github.com/canboat/canboat/commit/a64c65cf21db7db5b0ab15833d277647424de3d8))
* **ikonvert:** take the gateway off the bus when closing ([#919](https://github.com/canboat/canboat/issues/919)) ([e669c56](https://github.com/canboat/canboat/commit/e669c56e5178ef950f7e8cc93cd5b3f9512991d4))
* **ikonvert:** write the PGN lists into the gateway ([#916](https://github.com/canboat/canboat/issues/916)) ([419988c](https://github.com/canboat/canboat/commit/419988c7bfaffec32d06e8d7e59fb2ee47301ee2))
* **ngt1:** enable the application's PGNs in the Transmit PGN Enable list ([#917](https://github.com/canboat/canboat/issues/917)) ([100bf1b](https://github.com/canboat/canboat/commit/100bf1bdd2e07bf8991105f7d0b697ee38826d42))
* **rust:** public sans-I/O gateway codecs (canboat::codec) ([#925](https://github.com/canboat/canboat/issues/925)) ([f12402c](https://github.com/canboat/canboat/commit/f12402c4b5c5304180455a512f9ab3b0660cc1b3))
* **socketcan:** advertise the application's PGNs in the PGN 126464 lists ([#915](https://github.com/canboat/canboat/issues/915)) ([9809515](https://github.com/canboat/canboat/commit/980951597c554ea44a99aad8dd712fb35448575f))
* **socketcan:** learn transmitted PGNs into the advertised Transmit list ([#918](https://github.com/canboat/canboat/issues/918)) ([b697140](https://github.com/canboat/canboat/commit/b697140c6abcce8ba3ffbf31bed596c6bbef9435))
* **usb:** open FTDI gateways such as the NGT-1 directly over USB ([#926](https://github.com/canboat/canboat/issues/926)) ([d7371bb](https://github.com/canboat/canboat/commit/d7371bb2f88fad24856d6c8c786539fa7c133115))


### Fixed

* **address-claim:** log contests, move up from the preferred address, forget stale claims ([#920](https://github.com/canboat/canboat/issues/920)) ([c234ae7](https://github.com/canboat/canboat/commit/c234ae70c7f8c1b52c7549d2207f004c2cabc9a7))
* **keel:** honour # format=FAST headers in harvest ([#914](https://github.com/canboat/canboat/issues/914)) ([13b5f41](https://github.com/canboat/canboat/commit/13b5f4171b7f1df669f3963d2ab2279eb2305c7b))
* **ngt1:** stamp received frames with host time, not the device clock ([#927](https://github.com/canboat/canboat/issues/927)) ([b7a98c2](https://github.com/canboat/canboat/commit/b7a98c2758b5ddf2410bdad011500bd48767981b))
* output kWh and Ah fields as J and C under -si ([#922](https://github.com/canboat/canboat/issues/922)) ([18acdda](https://github.com/canboat/canboat/commit/18acdda13db333e6ecdd8c27b65cc95ec0c7e611))

## [8.2.1](https://github.com/canboat/canboat/compare/v8.2.0...v8.2.1) (2026-09-23)


### Changed

* **rust:** collapse the workspace into the single canboat crate ([#907](https://github.com/canboat/canboat/issues/907)) ([56f3954](https://github.com/canboat/canboat/commit/56f3954ed005387e200bd770b70f7ebfebf9edc3))

## [8.2.0](https://github.com/canboat/canboat/compare/v8.1.0...v8.2.0) (2026-09-23)


### Added

* **126720:** add Fusion "Set Setting" (Proprietary ID 15) ([#867](https://github.com/canboat/canboat/issues/867)) ([1765550](https://github.com/canboat/canboat/commit/1765550d6d69679e057bf9c5b6eaab448f3be7b9))
* **database:** add an ADDRESS field type for fields holding a bus address ([#904](https://github.com/canboat/canboat/issues/904)) ([bc40bb8](https://github.com/canboat/canboat/commit/bc40bb8ffbc3a00ad144b7b56cf422023e44d9a0))
* **decode:** resolve an INDIRECT_LOOKUP key by position, fixing repeating sets ([#892](https://github.com/canboat/canboat/issues/892)) ([0f6e0e1](https://github.com/canboat/canboat/commit/0f6e0e1db14511f346900b14bfca82cf8a5731fa))
* **fusion:** add aux gain command and signed gain ([#880](https://github.com/canboat/canboat/issues/880)) ([dbceaca](https://github.com/canboat/canboat/commit/dbceaca63d1e86e5fc15c876369e32026dced10f))
* **fusion:** add samples, fix spellings and normalise label casing ([#883](https://github.com/canboat/canboat/issues/883)) ([92d2116](https://github.com/canboat/canboat/commit/92d21169ad78907732c16785ff920d5ba715bed1))
* **fusion:** add tuner command ([#878](https://github.com/canboat/canboat/issues/878)) ([a56954f](https://github.com/canboat/canboat/commit/a56954f9b373976ee40ac740d9620428e17f2301))
* **fusion:** add zone control commands ([#884](https://github.com/canboat/canboat/issues/884)) ([b31c4ce](https://github.com/canboat/canboat/commit/b31c4cea0d034fd0622a2d283e4e6514fd92f5b3))
* **fusion:** correct the low pass filter cutoffs to 50 Hz and 80 Hz ([#894](https://github.com/canboat/canboat/issues/894)) ([c50311f](https://github.com/canboat/canboat/commit/c50311fa51a75affdd6322bae5334b93a3ee6cd9))
* **fusion:** correct the setting id table against Garmin's own enumeration ([#893](https://github.com/canboat/canboat/issues/893)) ([5c21f6f](https://github.com/canboat/canboat/commit/5c21f6f68d144d4d41c2767d119daf57c78259c3))
* **fusion:** correct zone control status definitions ([#881](https://github.com/canboat/canboat/issues/881)) ([06e6792](https://github.com/canboat/canboat/commit/06e67920283798cab5e518edcbea250167669459))
* **fusion:** decode External and Internal Amp Gain (130820 message ids 32860/32861) ([#895](https://github.com/canboat/canboat/issues/895)) ([aebe02c](https://github.com/canboat/canboat/commit/aebe02ce92774b348c3fd3dd63e821dc2965350b))
* **fusion:** decode RDS station names, via a new per-field encoding: declaration ([#901](https://github.com/canboat/canboat/issues/901)) ([4745d4d](https://github.com/canboat/canboat/commit/4745d4dc285e9102ed9b7cc576bd4a8e5e2bc833))
* **fusion:** decode Set Device Name (126720 proprietary id 29) ([#897](https://github.com/canboat/canboat/issues/897)) ([f7f088b](https://github.com/canboat/canboat/commit/f7f088b49d58f5b4a0feb9b29c288b0ae18a7880))
* **fusion:** decode Set Equalizer, Set All Sublevels, Loudness and Zone Capabilities Extended ([#887](https://github.com/canboat/canboat/issues/887)) ([2e78e57](https://github.com/canboat/canboat/commit/2e78e57a141443ef741717fc38716afca184a0c7))
* **fusion:** decode setting values via an indirect lookup, starting with Tuner Region ([#890](https://github.com/canboat/canboat/issues/890)) ([62564f5](https://github.com/canboat/canboat/commit/62564f5a5375ff47aff46c0878a7036204897b1c))
* **fusion:** name 26 more 130820 status messages from Garmin's enumeration ([#896](https://github.com/canboat/canboat/issues/896)) ([4f934a1](https://github.com/canboat/canboat/commit/4f934a1addaaa25199bffa320e51c3877ed16ad4))
* **navico:** decode Simnet ZC1/OP40 key PGN 65332 ([#874](https://github.com/canboat/canboat/issues/874)) ([e714ad4](https://github.com/canboat/canboat/commit/e714ad43ba9b4d3782d13afa488b84246a8b8c60))
* **quirk:** add gps-relay, re-sending a rolled-over device's data with the dates fixed ([#876](https://github.com/canboat/canboat/issues/876)) ([7a7a99e](https://github.com/canboat/canboat/commit/7a7a99e098c7849ecc91cf4c9c8ff3204081baed))
* **quirk:** let gps-rollover name the devices whose every date is wrong ([#873](https://github.com/canboat/canboat/issues/873)) ([e6a6d72](https://github.com/canboat/canboat/commit/e6a6d7245c768f319863d6c20278f38794e185e5))


### Fixed

* **analyzer:** stop truncating a string at an interior 0xff ([#903](https://github.com/canboat/canboat/issues/903)) ([b5aa322](https://github.com/canboat/canboat/commit/b5aa322441b40d0b97ed63cacd42a1c243f844b9))
* **bridge:** serialise the test-only GPS rollover switch in pipeline tests ([#885](https://github.com/canboat/canboat/issues/885)) ([5d443c2](https://github.com/canboat/canboat/commit/5d443c26d46a4ab438a63589531a8b1af80bf487))
* **fusion:** define tuner preset value semantics ([#879](https://github.com/canboat/canboat/issues/879)) ([bdbd8ee](https://github.com/canboat/canboat/commit/bdbd8eeb346e2e13dc039d7d86c3e8fdd1b34629))
* **fusion:** sample the four PGNs that were wrongly believed unsampleable ([#889](https://github.com/canboat/canboat/issues/889)) ([8fd3f14](https://github.com/canboat/canboat/commit/8fd3f14b4fa7b53d155bb1111bdbcb923d72443f))
* **server:** stop echoing input-port writes back into the pipeline ([#906](https://github.com/canboat/canboat/issues/906)) ([c567705](https://github.com/canboat/canboat/commit/c5677058a9c8f51ceb1eec60b0c75de361b9aac0))

## [8.1.0](https://github.com/canboat/canboat/compare/v8.0.0...v8.1.0) (2026-08-30)


### Added

* **database:** correct misspelled labels and descriptions ([#858](https://github.com/canboat/canboat/issues/858)) ([ada516c](https://github.com/canboat/canboat/commit/ada516c5bd0cff53b353304863fdd9c0f4e815ef))
* **quirk:** correct dates from a GPS that missed the week rollover ([#863](https://github.com/canboat/canboat/issues/863)) ([8fcfd48](https://github.com/canboat/canboat/commit/8fcfd4818e95775e607d1157fda0c3a01ff9d404))


### Fixed

* **analyzer:** decode 8-bit string fields as UTF-8 with a Latin-1 fallback ([#866](https://github.com/canboat/canboat/issues/866)) ([15807ce](https://github.com/canboat/canboat/commit/15807ce529627db407e0d9ba68bd34d022579afa))

## [8.0.0](https://github.com/canboat/canboat/compare/v8.0.0-beta3...v8.0.0) (2026-08-25)


### Added

* **database:** add Yanmar, Fusion, Garmin, and AIS packet data ([135d042](https://github.com/canboat/canboat/commit/135d04224ad56ba20472c8907c815c80867b7df1))
* **database:** author minLength for PGNs that appear short on the wire ([d15a487](https://github.com/canboat/canboat/commit/d15a487d3a0e16677ec76f5f0fac95835daf9e4b))
* **database:** give 129039/129793/129794 their trailing Sequence ID ([1d92c86](https://github.com/canboat/canboat/commit/1d92c86cf327809fafc68933f64730791e13afc0))
* **database:** refine Yanmar, Fusion, Garmin, and AIS definitions ([a2908ea](https://github.com/canboat/canboat/commit/a2908eae152a4d35aca9ca532170eacf58abec44))


### Fixed

* **65020:** apparent power is in VA, not VAR ([#853](https://github.com/canboat/canboat/issues/853)) ([a4901df](https://github.com/canboat/canboat/commit/a4901df6135444814f4294faec1b14f0231b139e))
* **rust:** satisfy clippy 1.98's chunks_exact_to_as_chunks ([866c509](https://github.com/canboat/canboat/commit/866c509cc23b121445773413a65c1f7b490c8ad3))


### Internal

* release 8.1.0-beta3 as 8.0.0 ([#857](https://github.com/canboat/canboat/issues/857)) ([c44541c](https://github.com/canboat/canboat/commit/c44541c7d779f74cc194e4afcc3cf51172132bbf))

## [8.0.0-beta3](https://github.com/canboat/canboat/compare/v8.0.0-beta2...v8.0.0-beta3) (2026-08-13)


### Added

* **127751:** decode DC Voltage/Current as single-frame, not fast packet ([981883f](https://github.com/canboat/canboat/commit/981883f0707b9a66966ab40b0a3f973529afa8d9)), closes [#829](https://github.com/canboat/canboat/issues/829)
* **130824:** decode Maretron annunciator status and its 126208 command path ([73aac89](https://github.com/canboat/canboat/commit/73aac89cd10d58b6f7c46c9502871dd06e9f4616))
* **database:** 467 Humminbird is a transposition of 476 ([89413b9](https://github.com/canboat/canboat/commit/89413b92a2c7535778f25f89f084463cfce32c2d))
* **database:** add Sleipner S-Link thruster PGNs ([050ed5b](https://github.com/canboat/canboat/commit/050ed5b53c4e4488ee39eba46a577a9a1af1106a))
* **database:** correct the NMEA 2000 manufacturer names ([5d7d1c1](https://github.com/canboat/canboat/commit/5d7d1c10fc7c3b872f492e8a156b4b95df978f19))
* **database:** give J1939 its own manufacturer-code table ([db0d58f](https://github.com/canboat/canboat/commit/db0d58fde15eefee23d60632bcee171dc7765266))
* **database:** import the ISO 11783/J1939 manufacturer registry ([88b3f05](https://github.com/canboat/canboat/commit/88b3f05f0d9d69ae659e56d3fa3f368659b93b49)), closes [#837](https://github.com/canboat/canboat/issues/837)
* **j1939:** add 22 engine, aftertreatment and fluid PGNs ([e1f9556](https://github.com/canboat/canboat/commit/e1f95567ba2ecd6d502236a4d09642e4a233336c))
* **j1939:** add transmission, rated power and gear PGNs ([bf6cfe7](https://github.com/canboat/canboat/commit/bf6cfe7adebfd86286fcbc80b7524d5e2b10f3d0))
* **j1939:** complete the standard engine PGN definitions ([253bebd](https://github.com/canboat/canboat/commit/253bebd7d38152532487caa9f1adf651dca8df4e))
* **j1939:** J1939 schema flavor for the Rust tools, with candump input ([8c2ab99](https://github.com/canboat/canboat/commit/8c2ab99b2510d0e142dcf9b6f19b1ac273369bbb))
* **sleipner:** correct S-Link thrust command split, add PPC thruster telemetry ([4b1ad62](https://github.com/canboat/canboat/commit/4b1ad62b496a9b66fa4accf3bed18148e0d57e70))


### Fixed

* **130819:** correct annunciator control path and capture provenance ([1e1929b](https://github.com/canboat/canboat/commit/1e1929b2083852cb865476e43b18e47bf6678e4f))
* **decode:** apply the range-derived sentinels to hints-less number fields ([5696fca](https://github.com/canboat/canboat/commit/5696fca1e69d664cb4bae3480ad8431d8fa753e5)), closes [#823](https://github.com/canboat/canboat/issues/823)
* **docs:** correct arming command count and command fixture labelling ([2855aba](https://github.com/canboat/canboat/commit/2855aba466ebca4897ae21ec47c8060efabedaea))
* fold the release re-stamp into release-please's own commit ([67a580c](https://github.com/canboat/canboat/commit/67a580ccd4fde032988ed4410ee1d4688b8c3962))
* **keel:** enforce R01's allowed keys and enum membership in the loader ([8aac808](https://github.com/canboat/canboat/commit/8aac80880934348658d4f6fe0c87397cefb23984))
* **test:** stop the TCP port race failing CI on loaded runners ([deb14b2](https://github.com/canboat/canboat/commit/deb14b2a927f5e5f874c764a1f0720725c9dd672))


### Internal

* release 8.1.0-beta2 as 8.0.0-beta3 ([8c11316](https://github.com/canboat/canboat/commit/8c11316b71f1b13fbc56e1715f92ae31b7da38c3))

## [8.0.0-beta2](https://github.com/canboat/canboat/compare/v8.0.0-beta1...v8.0.0-beta2) (2026-08-05)


### ⚠ BREAKING CHANGES

* **json:** default decoded output to camelCase ids and SI units ([#814](https://github.com/canboat/canboat/issues/814))

### Added

* **129540:** decode the reserved nibble as GNSS System ([#792](https://github.com/canboat/canboat/issues/792)) ([08ea954](https://github.com/canboat/canboat/commit/08ea954f4d8c782523d6353784db5ab66d0b5bc3))
* **130842:** decode Furuno 6DOF roll/pitch/yaw rates ([#798](https://github.com/canboat/canboat/issues/798)) ([7fda918](https://github.com/canboat/canboat/commit/7fda91804e7ccdeb9cd262fd0930a1a626ab8833))
* **130850:** model the AP mode commands as the full 12 bytes ([#795](https://github.com/canboat/canboat/issues/795)) ([c9b2fc7](https://github.com/canboat/canboat/commit/c9b2fc7d7589d86a9128ddcbc5e1ba8043fd884a))
* **130850:** trim the catch-all AP command to the full 12 bytes ([#796](https://github.com/canboat/canboat/issues/796)) ([a1d4b54](https://github.com/canboat/canboat/commit/a1d4b54252b3a5f21e5b38fce29c7b64aa7a14cf))
* **canboat:** expose the JSON input driver as a library feature ([3130bf1](https://github.com/canboat/canboat/commit/3130bf1e44e6dcd5f3032de2f3c795ca4720e29c))
* **convert:** re-encode analyzer JSON to wire frames with --from json ([#800](https://github.com/canboat/canboat/issues/800)) ([294520b](https://github.com/canboat/canboat/commit/294520b5ab1715885b5bd2c9782d6cd524bb5d02))
* **encode:** match the VARIABLE target variant from the parameter pairs ([#811](https://github.com/canboat/canboat/issues/811)) ([c301bd5](https://github.com/canboat/canboat/commit/c301bd5f19ef607f3d9ebc73ad61676601f5efec))
* **interface:** network line gateways - Yacht Devices RAW and W2K-1 N2K ASCII ([#807](https://github.com/canboat/canboat/issues/807)) ([7664d29](https://github.com/canboat/canboat/commit/7664d29801af2f6fda5c10a9bae830af47cae4ed))
* **json:** default decoded output to camelCase ids and SI units ([#814](https://github.com/canboat/canboat/issues/814)) ([9a0ad2c](https://github.com/canboat/canboat/commit/9a0ad2c2a531c7be8505376a9de648a1daee01aa))
* **release:** publish the Rust canboat binary for Windows ([#808](https://github.com/canboat/canboat/issues/808)) ([b4e84cf](https://github.com/canboat/canboat/commit/b4e84cf6f1d92d948e2a38aa96d8dcb82a482cf5))
* **release:** publish the Rust canboat binary with every release ([#799](https://github.com/canboat/canboat/issues/799)) ([e33247c](https://github.com/canboat/canboat/commit/e33247ccd01b1110f59c9c773297510fa8ef2a0e))


### Fixed

* **convert:** keep the human PGN description in camelCase mode ([#810](https://github.com/canboat/canboat/issues/810)) ([b039e00](https://github.com/canboat/canboat/commit/b039e008eb00c55612405e7f24d2532f7d7d609c))
* **core:** build and run on wasm32 targets ([c981917](https://github.com/canboat/canboat/commit/c981917fd2aa713478896611dda39d0cf2d1b5e7))
* **encode:** absent repeating-list count encodes as zero ([#816](https://github.com/canboat/canboat/issues/816)) ([d7f47d8](https://github.com/canboat/canboat/commit/d7f47d82f527b3af3c31817862deb97bdf6ebae0))
* **fieldtypes:** drop the phantom terminating zero from STRING_LAU ([6fa05aa](https://github.com/canboat/canboat/commit/6fa05aa862522001a958cc43b8a9a1a3918519eb)), closes [#760](https://github.com/canboat/canboat/issues/760)
* **interface:** accept the C maretron-ipg device syntax in the shim ([#801](https://github.com/canboat/canboat/issues/801)) ([9737785](https://github.com/canboat/canboat/commit/973778585b9ba96d49d9cd739df254ff3d8d200f))
* **json:** always emit string-typed elements as JSON strings ([#793](https://github.com/canboat/canboat/issues/793)) ([d6a1cab](https://github.com/canboat/canboat/commit/d6a1cab1a3133cb55c6be8091889dd7a4939d629))


### Changed

* **socketcan:** fragment fast-packet TX through the shared helper ([#809](https://github.com/canboat/canboat/issues/809)) ([d3b3fbf](https://github.com/canboat/canboat/commit/d3b3fbf78eeb54e8a205ee94f517071d2124802f))


### Internal

* release 9.0.0-beta1 as 8.0.0-beta2 ([1c1dfdd](https://github.com/canboat/canboat/commit/1c1dfdda8e1e333fa41b57501682f2b33cfa7aa1))

## [8.0.0-beta1](https://github.com/canboat/canboat/compare/v7.1.0...v8.0.0-beta1) (2026-08-02)


### ⚠ BREAKING CHANGES

* the `n2kd` and `n2kd_monitor` binaries are no longer built or installed. Use `canboat n2kd`, or run `canboat install-shims` to get an `n2kd` symlink. The `/etc/default/n2kd` and `/etc/default/n2kd_nmea` sample configs are no longer shipped.
* **rust:** derive the compiled-in schema from database/*.yaml via keel
* **rust:** move the Cargo workspace to the repo root
* **rust:** drop canboat-wire, the binary port and the wire API
* **analyzer:** give match fields a real member, not a "=275" unit string
* analyzer-explain and analyzer-explain-j1939 are gone; use 'keel explain' for the text dump. The PGN database is edited under database/, not in analyzer/pgn.h.

### Added

* **126720:** restore shadowed variants and dedupe Maretron/BEP PGNs ([#744](https://github.com/canboat/canboat/issues/744)) ([7796fba](https://github.com/canboat/canboat/commit/7796fba0e861fc80f6cbe795c94d5b01326892ee))
* **130824:** decode B&G key-value roll/pitch/yaw rates ([#757](https://github.com/canboat/canboat/issues/757)) ([8f737e9](https://github.com/canboat/canboat/commit/8f737e93ba2a1dd8684d4bc267126c55173c3ee5))
* **130827:** decode Furuno NavPilot status ([#742](https://github.com/canboat/canboat/issues/742)) ([58a0f26](https://github.com/canboat/canboat/commit/58a0f26e4d53d5c58d0819ba0a030e035d042539))
* **analyzer:** normalize emitted timestamps to canonical ISO-8601 UTC ([#750](https://github.com/canboat/canboat/issues/750)) ([8f33ead](https://github.com/canboat/canboat/commit/8f33eadc17835df070b67cb8951118973bc98e9b)), closes [#749](https://github.com/canboat/canboat/issues/749)
* **analyzer:** one full-precision pi, not three approximations ([5c4d296](https://github.com/canboat/canboat/commit/5c4d2965d50df76fb7cb0c4b2660edfbca344e20))
* **convert:** expose the analyzer's output flags on `canboat convert` ([52869c4](https://github.com/canboat/canboat/commit/52869c43c41f42ca67cabfe111bab94ec1cc1292))
* decode Garmin autopilot scalar transport over PGN 126720 ([#688](https://github.com/canboat/canboat/issues/688)) ([#692](https://github.com/canboat/canboat/issues/692)) ([3f6ce56](https://github.com/canboat/canboat/commit/3f6ce561f933c3e14769c4c6aa605c341d9f361b))
* **furuno:** correct PGN 130845 satellite record layout and decode Baseline status ([#723](https://github.com/canboat/canboat/issues/723)) ([e72b6d5](https://github.com/canboat/canboat/commit/e72b6d5c4790ff1b77f67913d299d76547be1fb7))
* **garmin:** decode PGN 126720 Garmin Autopilot Key Value Data ([b034041](https://github.com/canboat/canboat/commit/b034041fd6e9bc56a2e33f2c5ae4873a59903266))
* **garmin:** Reactor autopilot mode state, voltage fix, and field lookups ([#753](https://github.com/canboat/canboat/issues/753)) ([a349344](https://github.com/canboat/canboat/commit/a349344fdb10402686bc43d01b99eecd396be96b))
* **keel:** + New Lookup wizard ([ecdb5cb](https://github.com/canboat/canboat/commit/ecdb5cb8931d16d815674609b9c64f11c0914e64))
* **keel:** add 'keel harvest' subcommand + YDWG RAW parsing ([2270304](https://github.com/canboat/canboat/commit/22703040a0de61634da34911bde14a629fa4764d))
* **keel:** add 'keel rules' subcommand; rule inventory lives in source ([c591a28](https://github.com/canboat/canboat/commit/c591a28675b92912c7dc98ec9708be6f7d307c2f))
* **keel:** allowLookupWidthMismatch opt-in; resolve F2, answer F3 ([1e0ca5b](https://github.com/canboat/canboat/commit/1e0ca5b319a134f24b9daca983b8636bad211384))
* **keel:** author repeating field sets in the editor ([f2fcdde](https://github.com/canboat/canboat/commit/f2fcddeb1de3f33c898edad293c86c9cfa58b406))
* **keel:** author the BINARY bit-length reference instead of guessing it ([fb1d280](https://github.com/canboat/canboat/commit/fb1d2801b4dd3bcf92d487b169736684d706b24f))
* **keel:** convert Actisense/iKonvert BEM pseudo-PGNs; add QUIRKS.md catalog ([3cac460](https://github.com/canboat/canboat/commit/3cac46033349a38e6954fa225ec4373f0f2486ca))
* **keel:** decoder core, sample parsing/reassembly, keel decode, R40 sample tests ([d2b24ea](https://github.com/canboat/canboat/commit/d2b24ea7710041438a3a5204fbafc0402cebc363))
* **keel:** DYNAMIC_FIELD_VALUE takes its type+length from the key ([44756e1](https://github.com/canboat/canboat/commit/44756e13d20d63e380a0fe811872bab62846999d))
* **keel:** editor - explicit Validate button + resizable sidebar ([04906fa](https://github.com/canboat/canboat/commit/04906fa2ddb9f6fbd3aa8fea8db3b59b95e4cdef))
* **keel:** editor - rich fieldtype picker, type-mandated attributes, auto preamble ([040eb8b](https://github.com/canboat/canboat/commit/040eb8b8ecd5814928324448dedfce021833ac68))
* **keel:** editor — grid usability, note help, reserved/spare lockdown ([c8ba783](https://github.com/canboat/canboat/commit/c8ba7837a5fe3488e49261cf09dcda1c45d51864))
* **keel:** editor — match value-name suggestions; emit ranges as floats ([8317042](https://github.com/canboat/canboat/commit/8317042f5b9a55ac358340f11833983465e1ab3f))
* **keel:** editor — one-field modal with per-attribute help + lossless save ([1ca0bd9](https://github.com/canboat/canboat/commit/1ca0bd9d7cbf193bcb20406938c7b2d84c63c558))
* **keel:** editor round 2 - evidence for existing PGNs, lookup view/edit ([5a786d2](https://github.com/canboat/canboat/commit/5a786d2898189e1c8ccf97df54eec3dbea5764b4))
* **keel:** editor scratch mode + undo-this-edit ([6fd2cb7](https://github.com/canboat/canboat/commit/6fd2cb774f69910ff0968beac24b526a477b1439))
* **keel:** emit Resolution at full precision, restore the exact values ([8121860](https://github.com/canboat/canboat/commit/81218605b43e99b58bcbe328b6e061a74460c2c2))
* **keel:** emit the Rust tables so the crates can be published ([8ad0d78](https://github.com/canboat/canboat/commit/8ad0d78e8877ec7c0b481d25f32073b879dbca80))
* **keel:** entered data never matches a fallback PGN ([c67bc49](https://github.com/canboat/canboat/commit/c67bc4933223d900137f197d13269d61250d520c))
* **keel:** evidence grid - coalesced field spans, exact bit spans from decode ([d28ea4c](https://github.com/canboat/canboat/commit/d28ea4c34b7e54bd0bbdac7cc7d81efeb86cbf99))
* **keel:** J1939 database tree; fix pgn-j1939.h data bugs found on the way ([3c3d29e](https://github.com/canboat/canboat/commit/3c3d29e86d3a4d0ce7ccecff088d3aa803464bb0))
* **keel:** live decode shows DATE/TIME/DURATION in human form ([fae3eaf](https://github.com/canboat/canboat/commit/fae3eafe1fe71a5848c655ff30905dee1ad26a14))
* **keel:** lookup editor handles triplet and fieldtype kinds ([d9c127b](https://github.com/canboat/canboat/commit/d9c127b583bebae57c7d1554c18d01b5bc097a44))
* **keel:** PGN database migration step 1 - YAML source tree + byte-identical XML round trip ([18b998f](https://github.com/canboat/canboat/commit/18b998f24b68bd223d67ffb9ff8acab2328d61fe))
* **keel:** post-save dialog with next-step actions + /api/generate ([8c5b663](https://github.com/canboat/canboat/commit/8c5b6631dbc45053e7a9bc7401ef44259357f059))
* **keel:** R14 — a field may not re-specify type-fixed bits/resolution ([2116b6d](https://github.com/canboat/canboat/commit/2116b6d72f99eb8853a7ed321ee1f255957f4b17))
* **keel:** R15 — assert a variable-length BINARY field's bit-count field ([d55150c](https://github.com/canboat/canboat/commit/d55150c16a867a24bf03ebf089f041bb442a1ba6))
* **keel:** re-harden R20 to error now that duplicates are pruned ([316fae1](https://github.com/canboat/canboat/commit/316fae1f7fbd5663e6bdd913560b1174c9cc37c2))
* **keel:** step 2 - rule engine (keel check) ([f714bf0](https://github.com/canboat/canboat/commit/f714bf0737a67baa760bed9315a3595ddd4301f6))
* **keel:** step 3 - generate the C tables from database/ ([60509d8](https://github.com/canboat/canboat/commit/60509d8a399769d55d91b5b9c4ee01440314224e))
* **keel:** step 4 - port pgn.h/lookup.h research comments to YAML notes ([681891d](https://github.com/canboat/canboat/commit/681891d11776128d19f2c414a543ea3d55f49c7c))
* **keel:** suggest near-miss variants to clone from ([c5efc73](https://github.com/canboat/canboat/commit/c5efc739e5f430a2c509eebab7b58c784df67ed2))
* **keel:** surface unnamed lookup values as evidence, wire to enum editor ([4116a15](https://github.com/canboat/canboat/commit/4116a150b558dca3b0a2f0325b071f7b533a44cd))
* **keel:** the editor - keel edit wizard with evidence grid and live decode ([03ffff5](https://github.com/canboat/canboat/commit/03ffff5e1a50d62b147d015a378988724cddba23))
* **keel:** validate match values (R13); accept lookup names in match ([320977e](https://github.com/canboat/canboat/commit/320977ea9a73feff3bf706068613dd535956d8b3))
* **navico:** add 130824 B&G start-line & MOB position keys ([#708](https://github.com/canboat/canboat/issues/708)) ([2938fd8](https://github.com/canboat/canboat/commit/2938fd80be71d3c2117c35f823007ed069c67d08))
* **navico:** add compass auto-calibration mode key; fix Local field units (130845) ([#720](https://github.com/canboat/canboat/issues/720)) ([e59571c](https://github.com/canboat/canboat/commit/e59571c5a47d3ce3eead7f2c7473913f9782a675)), closes [#718](https://github.com/canboat/canboat/issues/718)
* **navico:** correct PGN 65350 layout to normalized magnetic field vector X/Y/Z ([#719](https://github.com/canboat/canboat/issues/719)) ([4426234](https://github.com/canboat/canboat/commit/44262343b2bec327b8ad26c3eacbdaa70e149486)), closes [#716](https://github.com/canboat/canboat/issues/716)
* **navico:** decode five proprietary Navico/Simrad/Lowrance PGNs ([#743](https://github.com/canboat/canboat/issues/743)) ([6f47c34](https://github.com/canboat/canboat/commit/6f47c343b67db04c53b34b1126a3a1d04eca0768))
* **navico:** decode PGN 130822 Command 3 "Bulk Report 3" Section 10 settings ([#733](https://github.com/canboat/canboat/issues/733)) ([ac21513](https://github.com/canboat/canboat/commit/ac21513352688a90d253a3f185347b2ca086ef24))
* **navico:** decode PGN 130823 directory records, 130817 feature-unlock, and harden group-function/key-value handling ([#741](https://github.com/canboat/canboat/issues/741)) ([c41bdd5](https://github.com/canboat/canboat/commit/c41bdd5c90c454072b695014a5c9ace90ded226e))
* **navico:** decode PGN 130845 display unit-preference keys ([#729](https://github.com/canboat/canboat/issues/729)) ([dab64cd](https://github.com/canboat/canboat/commit/dab64cd0b409aa3e4c2e11ce92a3e91b00e043f1))
* **navico:** decode PGN 130845 instrument damping settings ([#730](https://github.com/canboat/canboat/issues/730)) ([#731](https://github.com/canboat/canboat/issues/731)) ([244abdf](https://github.com/canboat/canboat/commit/244abdfdcbe9aa7b8c432448f6dfd47742c4d552))
* **navico:** decode proprietary PGNs 65303/65304, 130823, 130852 ([#728](https://github.com/canboat/canboat/issues/728)) ([5003dff](https://github.com/canboat/canboat/commit/5003dff6c0d2358c14d0ae8d7c9f24a6bbfe90df))
* **navico:** decode SIMNET_ALARM_COMMAND 88 as Tack/Gybe Confirm ([#739](https://github.com/canboat/canboat/issues/739)) ([98b5240](https://github.com/canboat/canboat/commit/98b52409c879779c47c2826424dec13310591397))
* **navico:** drop PGN 130861 "Simrad: Engine Data" — no producer exists ([#721](https://github.com/canboat/canboat/issues/721)) ([28d39e7](https://github.com/canboat/canboat/commit/28d39e740e46c7aab40738e1cff85664e7046c55)), closes [#712](https://github.com/canboat/canboat/issues/712)
* **navico:** resolve PGN 65323 & 130840 Simnet Data Source Selection ([#725](https://github.com/canboat/canboat/issues/725)) ([20fee4f](https://github.com/canboat/canboat/commit/20fee4f49fc16305e1450a10808a865e11a062dc))
* **navico:** unify SIMNET_DISPLAY_GROUP into SIMNET_NETWORK_GROUP ([#732](https://github.com/canboat/canboat/issues/732)) ([1e6a7e6](https://github.com/canboat/canboat/commit/1e6a7e679e12b29f04861ee609f2e319f91f0dcd))
* **pk:** mark Function Code (126464) and Report (65305) as PartOfPrimaryKey ([#713](https://github.com/canboat/canboat/issues/713)) ([e0348ad](https://github.com/canboat/canboat/commit/e0348ade718c030c3312e6bd8542f221e76222a3))
* reassemble ISO 11783-3 Transport Protocol (PGN 60416/60160) messages ([#736](https://github.com/canboat/canboat/issues/736)) ([339669b](https://github.com/canboat/canboat/commit/339669b8e6862a859a5747a947d067215cdc372c))
* **rust:** derive the compiled-in schema from database/*.yaml via keel ([a358ff7](https://github.com/canboat/canboat/commit/a358ff728110bfc5b21703c82d2bd55851664438))
* **rust:** merge canboat-rs into rust/, reading the live schema ([aa122f8](https://github.com/canboat/canboat/commit/aa122f867650ecd46b3e2d68e534b723d97043fc))
* **seatalk:** add alarm IDs 112/113/122-125 and Bluetooth alarm group ([#709](https://github.com/canboat/canboat/issues/709)) ([893287b](https://github.com/canboat/canboat/commit/893287b2e93c14e6e318073a4878db5d436d9dc1)), closes [#552](https://github.com/canboat/canboat/issues/552)
* **socketcan:** manage the CAN link lifecycle via netlink ([114dd1a](https://github.com/canboat/canboat/commit/114dd1acaa37a645cca1f462d2bc778ceb50d36f))
* switchover - keel owns all generation (migration step 5) ([f4672e2](https://github.com/canboat/canboat/commit/f4672e2b2c127e5787e2060852ead92727501206))


### Fixed

* allow already reassembled messages to exceed the fast packet length ([#754](https://github.com/canboat/canboat/issues/754)) ([35910de](https://github.com/canboat/canboat/commit/35910de74eb12f4961579ff6f93f92b8630d38a6))
* **analyzer:** decode 126208 parameters against a proprietary PGN ([d141155](https://github.com/canboat/canboat/commit/d141155d74897d2b0b19204a8f0c4618fa227872))
* **analyzer:** key JSON/text output on -camel mode, not camelName presence ([#746](https://github.com/canboat/canboat/issues/746)) ([f890862](https://github.com/canboat/canboat/commit/f8908620578172d9afb73cfc3f2cab8875e05b8b)), closes [#745](https://github.com/canboat/canboat/issues/745)
* **analyzer:** key naming decisions on showCamel mode, not camelName presence ([895b0b6](https://github.com/canboat/canboat/commit/895b0b64cce7ee57c0abdb0a16c988a14f1bc5f8))
* **ci:** drop --offline from the release Cargo.lock re-stamp ([a77a4e5](https://github.com/canboat/canboat/commit/a77a4e54e7e2ddb9e8dab46f7246659a1b4baaa6))
* **ci:** re-stamp rust/Cargo.lock on the release PR ([49dbf3a](https://github.com/canboat/canboat/commit/49dbf3abb9ede57d9db038e9beda0680d7983f7a))
* decode STRING_LAU fields with 0xff encoding byte as empty ([#740](https://github.com/canboat/canboat/issues/740)) ([97881b5](https://github.com/canboat/canboat/commit/97881b53620d22913a66318aee854a1d4f41d892))
* don't let fast-packet frame 0 complete against stale frames ([#738](https://github.com/canboat/canboat/issues/738)) ([65d5599](https://github.com/canboat/canboat/commit/65d55997e2b4eeb006ded2475456503afbf9baee))
* escape control characters in JSON, and emit gateway status from the NGT-1 ([16103b6](https://github.com/canboat/canboat/commit/16103b69665c354174bcf04e805b24dea3e98c7b))
* **garmin:** drop 126720 key-value editor test data from this branch ([e99034f](https://github.com/canboat/canboat/commit/e99034f1db34b6ccf5d5c2dd10f6286e718e68aa))
* **keel/bootstrap:** add 'keel convert --xml' so resync prunes orphans ([f1b0dcb](https://github.com/canboat/canboat/commit/f1b0dcb2d7ec7c4e61cea0e2b5c9d0c0c14e7c79))
* **keel:** build on Windows; make Windows release resilient ([d74e5fb](https://github.com/canboat/canboat/commit/d74e5fb379e8f7e5793da48a458033449dbec3f4))
* **keel:** decode FLOAT and DECIMAL fieldtypes; show units + friendly conversions ([cbc84f8](https://github.com/canboat/canboat/commit/cbc84f82f0641d3e5dbf0b0306a61c0e8568dc2c))
* **keel:** decoded numbers print with resolution-derived precision ([730c411](https://github.com/canboat/canboat/commit/730c41153b6cfadefa269992c5464dc4e1549c5c))
* **keel:** don't let the Resolution round-trip shorten what %g prints exactly ([dac737e](https://github.com/canboat/canboat/commit/dac737e63e0499ae9d6abf789e2a8163b635ba86))
* **keel:** editor paste-first flow - known PGNs open with pastes as evidence ([3ebf9ec](https://github.com/canboat/canboat/commit/3ebf9ece08aaa98df261d7b00b6a21429b9e7d6f))
* **keel:** emit every lookup, not only those pinned in the order file ([3d0b642](https://github.com/canboat/canboat/commit/3d0b642881aae6e0b1ff2e9db1b699fedf4ae1a9))
* **keel:** field lookup references use the enum's kind; clearer R08 ([fc94a02](https://github.com/canboat/canboat/commit/fc94a0258068837004faba885bf04aa577370636))
* **keel:** link legacy_stdio_definitions on MSVC for snprintf ([e3af259](https://github.com/canboat/canboat/commit/e3af2596742585e02a09b7e2ea9b7a1278c69336))
* **keel:** lookup edit button was hidden; browse/edit enums from sidebar ([7b37784](https://github.com/canboat/canboat/commit/7b37784a9cfd45340d6e46d53e2854a193887523))
* **keel:** metadata fields drive the YAML + save path; guard wrong-file save ([7c932ac](https://github.com/canboat/canboat/commit/7c932ace0e2317c8f4188dbccc74b39cd20dc552))
* **keel:** newly-created lookup is usable in the same session ([fb0b242](https://github.com/canboat/canboat/commit/fb0b242ff535656e3e51b3562ffea66a4e018cf4))
* **keel:** R40 tolerates display-precision float expectations ([55458d7](https://github.com/canboat/canboat/commit/55458d7d8bed4267ecf5c873159e530d29c58bae))
* **keel:** shim falls back to v8.0.0 releases when 'latest' has no keel ([dff234f](https://github.com/canboat/canboat/commit/dff234f65b98db80a45743cbd2236f6f2bd079d9))
* **keel:** use M_PI for the rad range clamp, not 3.1415926 ([8b8f58a](https://github.com/canboat/canboat/commit/8b8f58a3e35299da51dfb62391588057a2376a1d))
* **lookup:** reconcile lookup bit-lengths with field widths ([#751](https://github.com/canboat/canboat/issues/751)) ([1bbcb9f](https://github.com/canboat/canboat/commit/1bbcb9f9a8d44c73810d0861be91f6ee47aa6f14))
* **navico:** correct 130822 Configuration Set naming and periodicity ([#734](https://github.com/canboat/canboat/issues/734)) ([5a328c4](https://github.com/canboat/canboat/commit/5a328c46a3f0146a3c75a75160791e5d73167cdd))
* print a sub-second duration as a decimal, not as raw units ([eae95a8](https://github.com/canboat/canboat/commit/eae95a8bd3b2eb8225d25f5d937ad3b662871043))
* **rust:** cap STRING_FIX to the message instead of dropping it ([94a8b3d](https://github.com/canboat/canboat/commit/94a8b3d7884e9658dce997ba09d0307b7aec066e))
* **rust:** decode DECIMAL as decimal pairs, not as an integer ([7c78a70](https://github.com/canboat/canboat/commit/7c78a70aa0f762d3f10c037ef6748e908807d53e))
* **rust:** detect the unavailable sentinel on 64-bit fields ([f71a5df](https://github.com/canboat/canboat/commit/f71a5dffda52fe4f0a3b35d93859fce7c7961f66))
* **rust:** don't let install-shims overwrite an installed program ([17e6c09](https://github.com/canboat/canboat/commit/17e6c09cd593af50a350bc3f23c54b3f1c91b09d))
* **rust:** don't strip sentinels from DYNAMIC_FIELD_VALUE fields ([4c05112](https://github.com/canboat/canboat/commit/4c051122282430d40309e3e75b947d79f952bfdb))
* **rust:** drop Out Of Range and Reserved sentinels from JSON ([a6bfcc8](https://github.com/canboat/canboat/commit/a6bfcc8131b5574865f353e0a711d9dee7c3494e))
* **rust:** honour DynamicFieldLengthOverhead when sizing dynamic values ([593d817](https://github.com/canboat/canboat/commit/593d817f028c502b6a2f24f10c1834f4e2ed8c06))
* **rust:** keep RESERVED and SPARE bytes at their bit position ([1399f34](https://github.com/canboat/canboat/commit/1399f345b98f5f9fe157d47a1c60f1256efb5d69))
* **rust:** keep set bits a BITLOOKUP enumeration does not name ([f8d7f61](https://github.com/canboat/canboat/commit/f8d7f6154411cac45adc95f4c165f271e14207e7))
* **rust:** let a near-tie round the way printf does ([3e3b1b4](https://github.com/canboat/canboat/commit/3e3b1b44b23dceb1947737a139c7034d775cdbf6))
* **rust:** let the decoder own the all-ones Reserved decision ([69d006d](https://github.com/canboat/canboat/commit/69d006dc255088f178fd11cbc3bc908f14705cbe))
* **rust:** match canboat on sub-byte BINARY and unnamed lookup values ([a31cf5e](https://github.com/canboat/canboat/commit/a31cf5e3ab19672c5ee0bf427c04387247460a3f))
* **rust:** print FLOAT fields with C's %g, not shortest-round-trip ([b1c2c71](https://github.com/canboat/canboat/commit/b1c2c714dcfca60a48939e8d4afad9095645b3a3))
* **rust:** reject a plain/fast line that carries no payload section ([204aee0](https://github.com/canboat/canboat/commit/204aee09d2b15d78732b5cfe3a4ec807fee43580))
* **rust:** render a non-zero SPARE inside an ISO NAME ([2fd38e5](https://github.com/canboat/canboat/commit/2fd38e56d9e17b9c7bc24bc848c7ead478ea2b0f))
* **rust:** require the direction token when detecting YDWG-02 ([bd53da4](https://github.com/canboat/canboat/commit/bd53da4a55936a0b0c85c3712ab98a86f5f641c9))
* **rust:** resolve 126208 parameter targets the way the C does ([f2cec7c](https://github.com/canboat/canboat/commit/f2cec7c6e45c14896b07a095756a87e244963bd4))
* **rust:** round ties to even when formatting fixed-precision floats ([0775cae](https://github.com/canboat/canboat/commit/0775caecd0d8120a4655c934767fd493d8f30bc4))
* **rust:** route a dynamic LOOKUP through the same unnamed-value rule ([4c08aa6](https://github.com/canboat/canboat/commit/4c08aa6f4191a57c830e37828f3b4f0b50313fd4))
* **rust:** size a zero-width BINARY from the preceding field ([82db1fa](https://github.com/canboat/canboat/commit/82db1fa86a8d303fb663e6bc104063ea1b45f36e))
* **rust:** suppress an MMSI above its RangeMax ([5be1fe7](https://github.com/canboat/canboat/commit/5be1fe7c886b2caafd7d961601fcb53f5f752fd1))
* **rust:** suppress the top two ISO NAME values ([f98bfb7](https://github.com/canboat/canboat/commit/f98bfb77185c4f038d4de368f5e067dd45daa7bb))
* **rust:** take a dynamic value's signedness from its field type ([e8e9757](https://github.com/canboat/canboat/commit/e8e97579521dec8e012007b7f9936b901646b640))
* **rust:** take the rest of the frame when a dynamic key won't resolve ([55a21fd](https://github.com/canboat/canboat/commit/55a21fd8dca28fb0298b7e6dcf812de47b74134b))
* **rust:** trim the whole isspace() set off decoded strings ([11a238f](https://github.com/canboat/canboat/commit/11a238fcaee83e35620a307f4e36d72cdf554440))
* treat an all-ones DECIMAL as not available ([56b5bab](https://github.com/canboat/canboat/commit/56b5bab1d8c25fab60c301f09217cfda5d5104bf))


### Changed

* **analyzer:** give match fields a real member, not a "=275" unit string ([0313398](https://github.com/canboat/canboat/commit/03133988efef78937f2b5d2ab7117ed8ab23c9ab))
* **keel:** nest repeating fieldsets under a repeat: block in YAML ([2ed2f93](https://github.com/canboat/canboat/commit/2ed2f93e254c0dc3a58cc4ccb8001573fb119c15))
* **keel:** port durable tool to Rust; Python demoted to bootstrap/ ([16baee5](https://github.com/canboat/canboat/commit/16baee573814f4903f73b82cddf2a7ef0edc28b9))
* remove the C n2kd and n2kd_monitor ([c5c29ea](https://github.com/canboat/canboat/commit/c5c29ea86806d3550114f96ab35fcdc311d63de2))
* **rust:** drop canboat-wire, the binary port and the wire API ([78ad505](https://github.com/canboat/canboat/commit/78ad50515397db4a2df0b3487c68ef4f21b6efb5))
* **rust:** move the Cargo workspace to the repo root ([9e9b987](https://github.com/canboat/canboat/commit/9e9b98720d743f283a6907575d3c1201d63dd0ac))


### Internal

* release 8.0.0 as 8.0.0-beta1 ([5448998](https://github.com/canboat/canboat/commit/5448998bbb506cfb18876cb7a7c71ab088ade8a0))

## [7.1.0](https://github.com/canboat/canboat/compare/v7.0.0...v7.1.0) (2026-06-30)


### Added

* **540:** per-field-type .sentinels + lookup top-of-range markers ([#704](https://github.com/canboat/canboat/issues/704)) ([ce03421](https://github.com/canboat/canboat/commit/ce03421e1d257569808a55404cbc7e672cf74716))
* **dbc:** multiplex proprietary PGN variants; move to docs/canboat.dbc ([#707](https://github.com/canboat/canboat/issues/707)) ([859bf85](https://github.com/canboat/canboat/commit/859bf859af76c6627b4cd357718dd830f2ac7d38))


### Fixed

* **navico:** rename PGN 130846 to "Simnet: Key Value - Long" ([#705](https://github.com/canboat/canboat/issues/705)) ([a2c9a43](https://github.com/canboat/canboat/commit/a2c9a4370cc7b356f8d7a58642c177851cdee209))

## [7.0.0](https://github.com/canboat/canboat/compare/v6.2.2...v7.0.0) (2026-06-29)


### ⚠ BREAKING CHANGES

* **navico:** PGN 130845 'repeatIndicator' and the trailing reserved field become 'instance' and 'source'. PGN 130846 is restructured: 'b', 'd' and the spare are removed; 'instance', 'operation' and 'source' added; 'key' widened from 16 to 24 bits.

### Added

* **540:** expose Unknown/OutOfRange/Reserved special values per field ([#672](https://github.com/canboat/canboat/issues/672)) ([20e98c7](https://github.com/canboat/canboat/commit/20e98c75673ac6eda0676a0fde0b33cc0ea8968a))
* **654:** reconcile PGN database against NMEA 2000 PDF v1.3 ([#671](https://github.com/canboat/canboat/issues/671)) ([813bef8](https://github.com/canboat/canboat/commit/813bef8d27f54e7edda7628d476568542dc4f672))
* **693:** "NMEA 2000 gateway: network status" PGN — rename + socketcan/actisense emission ([#698](https://github.com/canboat/canboat/issues/698)) ([a6f6c78](https://github.com/canboat/canboat/commit/a6f6c780730cec3154c7ce77d244d4bd9fcbfa84))
* add 8 missing PGNs from the NMEA 3.002 field-name list ([#655](https://github.com/canboat/canboat/issues/655)) ([#673](https://github.com/canboat/canboat/issues/673)) ([3efabb1](https://github.com/canboat/canboat/commit/3efabb13075d16c2a1e0f998415f17b4a5a4220f))
* decode Discrete Status 1 bitfield in PGN 127493 ([#419](https://github.com/canboat/canboat/issues/419)) ([#667](https://github.com/canboat/canboat/issues/667)) ([bd2fb6b](https://github.com/canboat/canboat/commit/bd2fb6b92cffba3497cd4c58b1ec77cdecdd7e18))
* fold canboat-py extended-decoder notes into Mercury PGN descriptions ([#689](https://github.com/canboat/canboat/issues/689)) ([#690](https://github.com/canboat/canboat/issues/690)) ([27ca9b5](https://github.com/canboat/canboat/commit/27ca9b5f9fe129077949c4a3acd7ff29555e4e39))
* **fusion:** decode additional 130820 status messages ([#682](https://github.com/canboat/canboat/issues/682)) ([906dcde](https://github.com/canboat/canboat/commit/906dcdebc653f9cc6fac0c50e4069acc1711ca44)), closes [#678](https://github.com/canboat/canboat/issues/678)
* **mercury:** decode VesselView-Link PGNs 130824/130825/130826/130829 ([#683](https://github.com/canboat/canboat/issues/683)) ([9f380a8](https://github.com/canboat/canboat/commit/9f380a8ac5694702fc4d818264a0fabae1fe785e))
* **navico:** decode 65313 Depth Quality and 130825 NDP2k Alert ([#686](https://github.com/canboat/canboat/issues/686)) ([8df21c8](https://github.com/canboat/canboat/commit/8df21c8466d9112f24828a119ec1b7717bd80358))
* **navico:** rework Simnet 130845/130846 Key/Parameter PGNs from firmware ([#701](https://github.com/canboat/canboat/issues/701)) ([9fe36ac](https://github.com/canboat/canboat/commit/9fe36ac99ad6f562c286798daac4f661757647a8))
* read Actisense W2K-1 files in actisense-serial ([#662](https://github.com/canboat/canboat/issues/662)) ([c460636](https://github.com/canboat/canboat/commit/c460636c218cc98c4c72f12c36bedc30865f6142))
* read PCAN-View trace files in candump2analyzer ([#250](https://github.com/canboat/canboat/issues/250)) ([#665](https://github.com/canboat/canboat/issues/665)) ([1123b97](https://github.com/canboat/canboat/commit/1123b975f5e97f8932e9ed673f56e9183b1f9b78))
* **victron:** decode VE.Can VREG registers via a key/value/type table (61184) ([#681](https://github.com/canboat/canboat/issues/681)) ([99c4c0a](https://github.com/canboat/canboat/commit/99c4c0ab6fae970b79fe3884019050b526a2666d)), closes [#677](https://github.com/canboat/canboat/issues/677)


### Fixed

* **126993:** heartbeat "Data transmit offset" is in milliseconds ([#696](https://github.com/canboat/canboat/issues/696)) ([d6afb2a](https://github.com/canboat/canboat/commit/d6afb2ab457a1e23d1a16f64a2001ac08939b3fa))
* avoid signed left-shift overflow in fast-packet reassembly ([#650](https://github.com/canboat/canboat/issues/650)) ([ef5b1c5](https://github.com/canboat/canboat/commit/ef5b1c50685abe550a12df561dba8a55ab1c97cb))
* correct SIMNET Alert bits field length to 64 bits ([#657](https://github.com/canboat/canboat/issues/657)) ([c104d8e](https://github.com/canboat/canboat/commit/c104d8e7bb2d53d7bae3dc56f92aa91dfee0fb0a))
* define PGN 127751 as fast packet, flag as unconfirmed ([#655](https://github.com/canboat/canboat/issues/655)) ([#669](https://github.com/canboat/canboat/issues/669)) ([a178ddf](https://github.com/canboat/canboat/commit/a178ddf8a95ffe2992dcc9616f1323f8d84780e2))
* don't fail a PGN when only a trailing reserved/spare field is short ([#663](https://github.com/canboat/canboat/issues/663)) ([#664](https://github.com/canboat/canboat/issues/664)) ([5788c7f](https://github.com/canboat/canboat/commit/5788c7f571ebf383e61f9c369357a94fda410442))
* drop the CANboat startup record from analyzer output under -fixtime ([#668](https://github.com/canboat/canboat/issues/668)) ([27c3ef7](https://github.com/canboat/canboat/commit/27c3ef706062b7c8d6f860a9c1c202c61da8b61b))
* guard int64 conversion of field range maximum ([#651](https://github.com/canboat/canboat/issues/651)) ([0c18ddc](https://github.com/canboat/canboat/commit/0c18ddcdcd670c2fcf8f4ee6ca1f3bf31b784d18))
* **json:** export Signed for keyed (DYNAMIC_FIELD_VALUE) field types ([#691](https://github.com/canboat/canboat/issues/691)) ([f705ea4](https://github.com/canboat/canboat/commit/f705ea4d6c0d701ae61c7ab306cc2e8e57396451))
* never write to a replayed file in actisense-serial ([#660](https://github.com/canboat/canboat/issues/660)) ([#661](https://github.com/canboat/canboat/issues/661)) ([2db94ad](https://github.com/canboat/canboat/commit/2db94ade17f5b735209404bbd5d55c0e63218ef4))
* prevent out-of-bounds read for out-of-range PGNs ([#649](https://github.com/canboat/canboat/issues/649)) ([a5a22b7](https://github.com/canboat/canboat/commit/a5a22b74b9ac5688019cba62669df08562cebd6f)), closes [#644](https://github.com/canboat/canboat/issues/644)
* treat ESC as an escape byte only in .ebl files ([#431](https://github.com/canboat/canboat/issues/431)) ([#659](https://github.com/canboat/canboat/issues/659)) ([2bc71c2](https://github.com/canboat/canboat/commit/2bc71c234140bc96ea5de458e2b54e093f382398))


### Changed

* rename CAMEL macro to ID_AND_NAME ([#526](https://github.com/canboat/canboat/issues/526)) ([#670](https://github.com/canboat/canboat/issues/670)) ([a4fd69a](https://github.com/canboat/canboat/commit/a4fd69a57e91a5f55c35485a4771d55824b0a450))

## [6.2.2](https://github.com/canboat/canboat/compare/v6.2.1...v6.2.2) (2026-06-24)


### Fixed

* drop CAN 1.0 (11-bit) standard frames ([#647](https://github.com/canboat/canboat/issues/647)) ([c9f5285](https://github.com/canboat/canboat/commit/c9f5285f0618ff3722fbd5c26471449c946beff7)), closes [#400](https://github.com/canboat/canboat/issues/400)

## [Unreleased]

## [6.2.1]

### Added

- Add socketcan-serial tool: bridge a Linux SocketCAN interface to/from canboat FAST format. Reassembles
  fast packets into whole PGNs (using a single/fast lookup table generated from canboat.json at build time
  for the mixed 0x1F000-0x1FFFF range), and timestamps received frames with the kernel SO_TIMESTAMP. Acts
  as a full ISO node: claims a source address (PGN 60928, scan-then-claim with conflict back-off);
  announces and answers Product Information (PGN 126996) and the Transmit/Receive PGN List (PGN 126464);
  NAKs addressed requests for unsupported PGNs (PGN 59392); sends a Heartbeat (PGN 126993) at the default
  60000 ms interval once claimed (-hb to change, 0 disables); and honours a Request Group Function
  (PGN 126208) that changes or disables the heartbeat rate, replying with an Acknowledge Group Function.
  The PGNs it generates itself (address claim, product info, PGN list, acknowledgements, heartbeat) are
  also echoed to stdout (unless -w), so a downstream consumer sees a complete picture of the bus.
- Simnet PGN 130840 Data Source Selection: replace the empty "Data User Group Configuration" stub with the
  Navico/Simrad source-selection broadcast (Manufacturer + sequence + Data Type + selected Source as 64-bit
  NMEA NAME). Adds SIMNET_DATA_SOURCE lookup with data-type ids confirmed by live bus probe: 17 Rudder
  Feedback, 19 Position, 27 Heading, 35 Depth, 36 Boat Speed, 42 Apparent Wind, 43 Barometric Pressure.
- Simnet/Navico PGNs 65323 and 130847 decoded from Triton2/AP48 firmware: 65323 (0xFF2B, Simrad) is a
  single-frame message emitted by AP48/Triton2/ZEUS heads and received by the autopilot; 130847 (0x1FF1F,
  Navico) is a length-prefixed ASCII identifier string emitted by Triton2/AP48/WS320.
- Furuno SCX-20 satellite compass: decode the proprietary config and satellite PGNs, verified against live
  bus captures. PGN 130845 (Multi Sats In View Extended) now decodes the per-antenna satellites-in-view
  records (report/antenna/page header, then repeating PRN/elevation/azimuth/SNR/range-residual; PRN ranges
  noted in the field description, including Furuno's Galileo = PRN - 131). PGN 130846 (Motion Sensor Status
  Extended) filled in (status + 25-byte data block). Added the Furuno (manufacturer 1855) variants of the
  config target PGNs 130833 (Ship Parameters and Antenna Position), 130834 (Speed-calculation Position) and
  130819 (Dead Reckoning Configuration); these are written by the SC_Setting_Tool via PGN 126208 Command
  Group Function, and defining the manufacturer variants lets the Command decoder resolve each parameter's
  value width. 130833 carries an inline comment documenting the 126208 field-addressed write mechanism.
- BEP Marine CZone proprietary PGNs: 65295 (CZone Alarm) and 65299 (CZone Alarm String Request). PGNs
  65301 and 130819 now decode their proprietary field layouts (both round-trip byte-for-byte; neutral field
  names are used where semantics are not yet known).

### Changed

- Simnet/Simrad autopilot PGNs refined from live AC-42 and NAC-3 captures (plus their control heads).
  65340 named "Autopilot Mode State" (was "AP Unknown 2") with standby/engaged class and engaged mode
  decoded (adds SIMNET_AUTOPILOT_MODE_CLASS and SIMNET_AUTOPILOT_MODE lookups); 65302 ("AP Unknown 1")
  structure fixed; 65420 ("AP Unknown 3") byte-6 sub-index noted; 130860 ("AP Unknown 4") AC-42/NAC-3
  differences noted; and 130851 gains "AP command Reply"/"Change Course" variants for the autopilot's
  addressed-reply form. Each explanation notes which autopilot computer emits the PGN.
- BEP Marine PGN 130820 renamed from "CZone Enumeration Reply" to "CZone Alarm String Response" (the
  response to a 65299 alarm string request) with Device ID / Channel / String fields aligned to the request.

### Fixed

- Furuno PGN 130843 (Heel Angle, Roll Information): the live heel angle was split across two mislabelled
  `UINT8` fields and the trailing angles were mislabelled. Decode the first signed 16-bit value as a single
  `Heel` angle (verified equal to PGN 127257 Roll over a live capture) and relabel the remaining fields.
- ikonvert-serial: always send a reset, so a previous run with a RX/TX list will not influence this run.
- ikonvert-serial: the synthetic PGN 262400 from the ikonvert report will contain the proper source address
  (whatever the iKonvert source address is, this is reported by the same PGN).
- analyzer: silence clang `-Wimplicit-const-int-float-conversion` warnings on macOS by making the
  `ISO_NAME_FIELD` rangeMax conversion explicit (`(double) UINT64_MAX`). The value is only a non-NaN marker;
  the explain/XML output already prints the exact integer for this field.

## [6.2.0]

### Added

- Add maretron-ipg tool: bidirectional TCP client for Maretron IPG100 N2K-to-Ethernet gateway.

### Changed

- n2kd: Replace global broadcast of ISO Request for Address Claim and Product Information with per-device targeted requests, spaced 1 second apart, only for devices that haven't sent the info in 5 minutes.
- **Breaking**: actisense-serial: `-p` (passthru) now matches the ikonvert-serial / maretron-ipg semantics — stdin lines are sent to the device *and* echoed to stdout, instead of being suppressed-from-device-but-not-echoed. The old behaviour ("skip device write") was a documentation/behaviour mismatch; the help text always claimed `-p` echoed to stdout but only `-o` actually did so. `-o` is kept as an alias for backward compatibility, but `-p` is now preferred and aligned across the three device readers. Users who relied on `-p` to suppress device writes should switch to `-r`.

### Fixed

- ikonvert-serial: Fix `-w` (writeonly) silently dropping every device message, including the `$PDGY,TEXT` / `$PDGY,ACK` responses that drive the init state machine. The device stayed in `N2NET_OFFLINE` indefinitely, so PGNs queued on stdin were never actually transmitted to the bus. Now ASCII control messages are parsed unconditionally so init runs to completion; N2K data frames are still parsed for device-liveness detection but suppressed before the stdout emit. `-r` (readonly) additionally no longer polls stdin and redirects fd 0 to `/dev/null` defensively.
- actisense-serial: Fix `-w` (writeonly) opening the device `O_WRONLY` and never reading it. The NGT-1 kept emitting bytes that backed up in the FTDI/USB driver's RX buffer (`CLOCAL` = no flow-control backpressure) until the kernel started dropping data. Now the device is opened R/W and inbound bytes are drained and discarded each loop iteration.
- actisense-serial: Fix `-r` (readonly) opening `O_RDONLY`, which caused both the startup `NGT_STARTUP_SEQ` (TX-list clear) write and the 20-second keepalive `writeMessage()` to fail silently against the read-only fd. It worked in practice only because the NGT-1's TX-list config persists across power cycles, so a previously-initialised device kept emitting all PGNs. Now `-r` opens R/W so the init actually lands, and stdin is redirected to `/dev/null` defensively.
- Fix strncpy truncation warning in emitCanboatStartupRecord.
- n2kd: Fix `%1f` typo in the VHW (Water Speed) NMEA 0183 formatter. The format width specifier had no precision, so the knots field printed at the default precision of 6 (e.g. `0.000000` instead of `0.0`).
- n2kd: Fix AIS `Communication State` (and other AIS BINARY-rendered fields) silently zeroing the 19-bit slot in AIVDM payloads. `aisInteger` previously called `atol("E4 10 01")` which stops at the first non-digit and returns 0 — losing the SOTDMA / ITDMA state on every type 1/2/3/4/9/18 sentence. It also returned just the first byte for `"56 00 02"`-style inputs whose first character is a digit. Now detects the space-separated hex-byte rendering and parses it little-endian, masking to the param's max.
- analyzer: Fix `g_ftf` global state leaking across records when a `LOOKUP_TYPE_FIELDTYPE` lookup misses. The `LOOKUP_FIELDTYPE` macros only assign `g_ftf` on a matching `case`, so an unknown key (e.g. an unrecognised SIMNET_KEY_VALUE) left whatever the previous record's lookup wrote there — making the subsequent `DYNAMIC_FIELD_VALUE` decode an unrelated Value with a stale field type. Now reset `g_ftf` before each FIELDTYPE lookup so a miss is observable downstream and the Value falls through `fieldPrintKeyValue`'s `g_ftf == NULL` branch to an empty BINARY blob.

## [6.1.9]

### Added

- #573: actisense-serial and ikonvert-serial now emit a `# format=FAST` header so the analyzer auto-detects the format correctly even when the first message is a short PGN.
- #381: Serial tools emit a CANboat Startup virtual PGN record with software version, source tool name, and device path.
- #603: Yamaha Gear Status PGN 65314 with Neutral indicator field.
- #624: Garmin SteadyCast AHRS ATT proprietary PGNs (126720): COG Source Valid Flag, Device Flags, Non-default Calibration Matrix Present, Set North State.
- #628: Decode six CZone (BEP Marine) proprietary PGNs: Circuit Control (65280), Alarm Event (65282), Channel State (65283), Circuit Status (65284), Module Announce (65290), Configuration Transfer (130816), Circuit Readings (130817), Enumeration Reply (130820).
- #565: Add PhysicalQuantity for all units: new DIMENSIONLESS_RATIO (for %, m/m, s/s) and SQUARE_ROOT_LENGTH (for sqrt(m)) physical quantities; map ppt/ppm to CONCENTRATION, semi-circle to ANGLE, semi-circle/s to ANGULAR_VELOCITY; enforce that all FieldTypes with a unit must reference a PhysicalQuantity.

### Fixed

- Fix iKonvert uptime field using wrong type (TIME with 0.0001s resolution instead of DURATION with 1s resolution).
- #623: Fix analyzer reading uninitialized stack memory from short fast-packet first frames.
- #630: Fix stack buffer overflow in Garmin CSV parser when Size exceeds FASTPACKET_MAX_SIZE.
- Harden all input parsers against buffer overflows from untrusted input lengths.
- #622: extractNumberNotEmpty: skip sentinel stripping when a field's explicit `.rangeMax` exactly matches the bit-size maximum, completing the #600 fix for PGN 60928 device instance fields.
- #626: Fix NULL function pointer crash in analyzer-explain XML output for MATCH_FIELD entries without a lookup.
- #625: Update stale external documentation URLs to current or web archive snapshots.

## [6.1.8]

### Added

- #621: Add "Signal K" as a Manufacturer
- #620: fix: change SID fields from BINARY to UINT8.
- #619: Added previously unknown `SEATALK_COMMAND` values.

## [6.1.7]

### Added

- PGN 130845: B&G improvements
- 19 Maretron product codes from MConnect (SMS100, MBB200C, DST110, GPS100, CLM100, GPS200, DST100, FFM100, RAA100, J2K100, IPG100, DCM100, EMS100, CLMD16, DSM250, DSM150, FPM100, MBB300C, MConnect)
- Sea Recovery Watermaker PGN 130816 and Webasto Status 2 PGN 130818
- Xantrex proprietary PGNs 130900, 130910-130913 (AC/DC status and configuration)
- Lumishore proprietary PGNs 65403 and 130939 (light status and control)
- Mercury Marine proprietary PGNs 65280 and 130829
- Yamaha proprietary PGNs (65329, 65344, 65424, 65472, 130945-130947, 130951, 131008, 131011-131012)
- Navico proprietary PGNs (65313, 65317, 130849, 130852)
- Navico Naviop switch PGNs 65440 and 65441
- B&G proprietary PGN 65330
- Simrad proprietary PGN 130861
- Suzuki proprietary PGNs (65298-65300, 65303-65304, 65315, 130830, 130837-130838)
- Yanmar proprietary PGNs (65280-65281, 65332, 65346, 65348-65349)
- Honda Marine proprietary PGNs (65280, 65284, 130816)
- Carling switchboard PGNs 65300 and 130921
- Carling Breaker Command PGN 61184
- Carling DC Configuration Command PGN 126720
- BEP Marine / CZone single-frame PGN stubs (65281, 65283, 65294-65297, 65299-65301, 65304, 65306, 65308, 65310-65311, 65314, 65316, 65325)
- BEP Marine / CZone fast-packet PGN stubs (130816-130826)
- BEP CZone Circuit Status PGN 65284 and Configuration PGN 130820
- Lumishore PGN 126720 stub
- Webasto HVAC Command PGN 130819
- HVAC Status PGN 130329 (26 fields)
- Maretron Dometic HVAC Status PGN 130828
- J1939 Electronic Transmission Controller 1 PGN 61142
- Maretron Alert family: PGN 130819 Alert Transmission, 130820 Alert Response, 130821 Alert Text, 130822 Alert Control identity headers
- Maretron proprietary PGN field layouts (65282, 65286-65291, 130818, 130824-130826, 130830, 130843)
- Maretron Windlass Operating Status PGN 130842
- PGN 130824 B&G: new lookup key 0x49 (Current Set)
- Related projects in README

### Fixed

- #592: Actisense timestamp parsing incorrect
- PGN 130824 B&G: corrected 9 mislabeled key-value lookup names based on firmware analysis (0x1e Outside Temperature, 0x34 Magnetic Variation, 0x4f Wind Speed True, 0x51 Wind Angle True, 0x56 Water Temperature, 0x59 True Wind Direction, 0x84 Current Drift, 0x9b Attitude Roll, 0xeb Water Speed)
- Status flags updated for 24 standard PGNs confirmed by MConnect (13 PACKET_PDF_ONLY to PACKET_INCOMPLETE, 9 PACKET_NOT_SEEN to PACKET_COMPLETE)
- Resolved PACKET_RESOLUTION_UNKNOWN for multiple PGNs via Maretron MConnect protocol definitions
- Maretron proprietary PGN field resolutions and names (65286-65291)
- Maretron Windlass PGN assignments corrected (130842-130844)
- PGN 130830: corrected field sizes for Maretron Dometic HVAC Status (16-bit to 8-bit)
- BEP Marine proprietary PGN stubs given unique names to avoid duplicate Ids
- SID field changed from BINARY_FIELD to UINT8_FIELD on 5 PGNs (127750 Converter Status, 127751 DC Voltage/Current, 65288 Seatalk: Alarm, 65359 Seatalk: Pilot Heading, 65360 Seatalk: Pilot Locked Heading).

## [6.1.6]

### Fixed

- #600: use full RangeMax for PGN 60928 device instance fields

## [6.1.5]

### Fixed

- #599: Update generated files not updated in 6.1.4

## [6.1.4]

### Added

- #598: Maretron improvements

## [6.1.3]

### Fixed

- #593: Improve Simnet Autopilot support

## [6.1.2]

### Fixed

- #590: Remove `analyzer/package.json`.
- #582: Updated interval, priority, and url for PGNs 126993, 130316, and 130574
- #588: Fix executable permissions in `make install`.
- Do not overwrite config files with `make install`.
- Print unsigned and signed temperature fields with the proper sign and precision.

### Added

- Furuno PGN 130817 and PGN 130818 (SCX-20)
- #584: Add Manufacturer Code and Industry Code to 130816 Fallback
- #581: Add manufacturer code for Simarine 
- #589: Update Seatalk1: Display Brightness, Shared

## [v6.1.1]

### Added

- #579: Reworked the PGN 126720 Raymarine specific PGNs

## [v6.1.0]

### Minor schema change

The XML schema has promoted LookupEnumeration MaxValue from 'int' to 'long' because there
are two lookups that use four bytes, the maximum unsigned value of that is not a valid int.

### Fixed

- ikonvert-serial: reset connection when no actual PGNs are received
- n2kd: Fix secondary key determination when multiple { } values are present
- n2kd: Fix secondary key determination for PGN 60928
- n2kd: Do not request product information for a stuck device whenever it sends a PGN
- n2kd: simplify product info and address claim requests
- #550: FUSION_REPEAT_STATUS and FUSION_SETTING Lookup Enumerations have MaxValue of 0
- #564: PGN 128520 field 'Track Status' is not a bit lookup
- #563: PGN 65240 field 'Manufacturer Code' should not have a unit
- #554: Fix print of geo positions in DMS format
- #562: Revert kWh -> J change; kWh is the underlying resolution so a more precise translation of the data.
- #560: MissingEnumeration NoCompanyFields should be MissingCompanyFields.
- #553: INDUSTRY_CODE 4 lookup value should be "Marine Industry", not "Marine".
- #566: Manufacturer fields for proprietary PGNs should not have pk attribute set"
- #541: add some primary key indicators
- #575: fix Maretron lookup field lengths
- #578: Add Seatalk1: Pilot Hull Type

### Added

- #555: Add Magenta colour to SIMNET_MODE_COLOR.
- #556: Fusion updates
- #558: Fusion updates
- #571: Maretron PGN 126720 field decoding improvements
- #577: Run tests for canboatjs, ts-pgns and related Signal K projects

## [v6.0.1]

### Fixed

- undo incomplete primary key update to n2kd making it not use any key.

## [v6.0.0]

### Explicity garantuee on Id values

PGN field names have been left the same as in v5.1.3, and only two fallback PGN ids have been changed.

From this point forward, we will garantuee that the <Id> values do not change.
We shall be making improvements to the <Name> values.

Therefore, all downstream consumers are urged to make sure they match on PGN Id and field Id, not name.

### Changed

This is a major upgrade because the old v1 xml and json files are no longer being
supplied.

This is a minor upgrade because there is a new interesting field added to the XML,
`PartOfPrimaryKey` which is a boolean attribute; any field carrying this (have the
field present with a `true` value) contributes to the _Primary key_ of the data --
e.g. any message with a different primary key is from a different source. Fields
like `Source Id`, `Message Id` or `Instance` will have this set to true.

Also, in n2kd `-json -nv` mode and in text mode all fields that refer to a PGN will explain
the meaning of the PGN value (if it is not a proprietary PGN number.)

Also, in n2kd `json -nv` mode any NAME fields that occur (so far, only in the Alerts PGNs)
will contain in the `name:` attribute a recursive expansion of the fields contained
in that single NAME field. These subfields are the same fields as described in PGN
60928 (Address Claim.)

Further possibly breaking changes in the definitions:

  * PhysicalQuantity:
    * GEOGRAPHICAL_COORDINATE has been split into GEOGRAPHICAL_LATITUDE and GEOGRAPHICAL_LONGITUDE.
    * SIGNAL_STRENGTH has been added.
    * DURATION has been added.
  * FieldType
    * PGN, ISO_NAME, DURATION have been added. They are specialisations of NUMBER, BINARY and TIME, which is what they were before.
    * Navico specific: fieldtype FIELDTYPE_LOOKUP is now named DYNAMIC_FIELD_LOOKUP. KEY_VALUE is now named DYNAMIC_FIELD_VALUE.
      Fieldtype DYNAMIC_FIELD_LENGTH has been added.
  * PGN
    * Fusion PGNs have been reworked.
    * PrimaryKey attribute has been added.
    * Many missing attributes such as priority have been added.
    * Fields have moved from being a plain NUMBER to LOOKUP because the lookup values are now known.
  * PGN names
    * PGN fallback 59392 is now correctly named 0xe8000xee00StandardizedSingleFrameAddressed instead 
      of 0xe8000xeeffStandardizedSingleFrameAddressed (note the ff -> 00 change).
    * PGN fallback 126720 is now correctly named 0x1ef000ManufacturerProprietaryFastPacketAddressed
      instead of 0x1ef000x1efffManufacturerProprietaryFastPacketAddressed.
  * PGN fields
    * Fusion PGNs have been reworked.
    
### Fixed

- Updated copyrights to 2025.
- Updated URLs to refer to web archive where needed and available (not all...)
- #475: FieldType VARIABLE should have the VariableSize attribute set to True.
- #474: PGN updates
- #473: PGN 129546 field lengths and types
- #472: PGN 127488 field Tilt/Trim is a percentage field
- #478: Make analyzer/pgn.xml+json obsolete
- #483: PGN 127506 field ripple voltage is 1 mV precision
- #489: Raymarine sends C style strings in `STRING_FIXED` fields
- #493: Remove Fallback filter from canboat.json
- #486: Missing identity designation in the canboat schema
- #500: PGN 129540 parameter Range residuals has incorrect resolution and unit
- #506: 0x1ED00 and 0x1EE00 are not single frame but fast packet
- #504: Document handling of max and two bit numbers
- #496: Show bitoffset for first variable length field
- #498: Document new findings regarding STRING_LZ fields.
- #499: DataTransmitOffset is in centiseconds, not millis.
- #508: Offset for Peukert coefficient is wrong.
- #509: Fix fusion transport lookup
- #514: Fix lookup for OFF_ON fields that control a setting (PGN 127502.)
- #522: Fix PGNs 130064-130074
- #521: Navico PGN 130817 contains unknown data, not product information.
- #517: PGN 130323 field Mode should be lookup RESIDUAL_MODE.
- #518: PGN 127510 + 127511 revised field lengths and lookups
- #525: Sync with latest publicly known sources
- #529: FIELDTYPE_LOOKUP -> DYNAMIC_FIELD_LOOKUP, KEY_VALUE -> DYNAMIC_FIELD_VALUE
- #533: Lookup SERIAL_BIT_RATE fixed, SIMNET_KEY_VALUE 11524 data type fixed
- #539: PGN 130565 field 8 repeats as well
- #541: Check primary key fields

### Added

- #488: Added Raymarine PGNS 130848 and 130918
- #481: Add manufacturer code for Revatek
- #482: Add PGNs 127747-127749.
- Updated manufacturer codes to refer to all companies known in Oct 2024.
- #501: Split TIME into TIME and DURATION.
- #503: Introduce PGN field type.
- #502: Introduce ISO_NAME fieldtype.
- #515: Rework Fusion PGNs.
- #523: Add support for .EBL file reading to actisense-serial.
- #530: Split GEOGRAPHICAL_COORDINATE into GEOGRAPHICAL_LATITUDE and GEOGRAPHICAL_LONGITUDE.
- #532: Add RMC sentence to n2kd nmea0183 output
- #535: Improve makefiles for cross compilation

### [5.1.3]

No functional changes, release because v5.1.2 was released incompletely.

### [5.1.2]

### Fixed

- #454: Fix 129538
- #469: Fix compiler warnings
- #461: fix 128520 and 130821 max string length
- #452: Add define to compile replay binary on strict linux systems
- #450: Maretron 130836 Switch Counter Status field lengths incorrect
- #468: Remove Unicode characters in canboat.json and canboat.xml
- #467: dbc-exporter build fails on newer python installations
- #466: RangeMax is incorrect for DECIMAL fields
- #465: Document obsoleteness of pgns.xml and pgns.json
- #463: Fast packet with size 223 (32 frames) doesn't assemble properly on 32 bit platform
- #464: PGN 127508 Voltage should be signed

### Added

- #356: Add GNSS type to PGN 129810

## [5.1.1]

- #451: candump2analyzer format 3 does not handle CRLF line endings correctly.

## [5.1.0] 

### Fixed

- #439: Improve PGN 65379 Raymarine 
- #442: Fix PGN 129799 Radio Frequency/Mode/Power field lengths and types.
- #423: Add support for Garmin Backlight level + day/night mode.
- #428: PGN 127509 is FAST, not SINGLE.
- #436: Fix length of field in PGN 65379 (Seatalk Pilot Mode).

### Added

- #444: Add analyzer2csv program and analyzer `-debugdata`.
- #445: Add default priority to explanations.
- #448: Add analyzer format `PLAIN_MIX_FAST`.
- #430: Add J1939 PGNs and `analyzer-j1939` and `analyzer-explain-j1939`.

## [5.0.3]

### Added

- #425: PGN 65293: Diverse Yacht Services: Load Cell
- Raymarine Seatalk1 Brightness and Color

### Fixed

- ikonvert-serial timestamps are now ignoring time from ikonvert itself.

## [5.0.2]

### Fixed

- Print raw negative times correctly (broken in 5.0.0).

### Added

- #420: Fusion track album ID lookup added
- Simnet 130845 multi-key/value pair PGN analysis

## [5.0.1]

### Added

- A new 'replay' binary has been added for help on MS Windows without Perl.

## [5.0.0]

Note: Changes to XML v2 (canboat.xml, canboat.xsd, canboat.xsl) so this will
constitute a new major release. The changes are small, the schema for canboat.xsd
has been bumped to 2.1. The differences are:
  - Dynamic field types, where a (repeating) set of fields defines a varying 
    field, can now have a 'lookup' as well. 
  - Some fields have changed from signed to unsigned.

To see the changes, use:

    git diff v4.12.0 docs/canboat.xml
    git diff v4.12.0 docs/canboat.xsd

### Added

- #413: docs: RangeMax for ENTERTAINMENT_PLAY_STATUS_BITFIELD is incorrect
- #309: Simrad Autopilot work (phase 1)
- #401, #407: Added 7 new device function values to PGN 65240 and 60928.
- #398: Add SIMNET_AP_EVENTS codes for B&G H5000 start features
- Add command to request PGN transmit rate change
- candump2analyzer: add support for Navico TCP candump
- n2kd: Add status port to show counts and intervals of received PGNs

### Fixed

- #414: Matched fields should show name, not bare value in explanation.
- #404: analyzer/canboat.xml: remove useless duplicate values from lookups.
- #403: analyzer: unsigned fields with offset / PGN 127513 peukert exponent was wrong.
- #411: analyzer: fix formatted printing of negative time offset values.
- #410: analyzer: make -raw produce standard raw format.
- ikonvert-serial: Improve iKonvert reset handling
- Remove unicode characters from source
- n2kd: write complete JSON state (use multiple blocking writes if necessary)
- #408: n2k_monitor: avoid n2kd monitor forking every 30s


## [4.12.0]

### Fixed

- #396: Add missing Fusion message ID loopup value
- #395: Altitude in PGN 129798 (SAR AIS) should be 32 bits
- #394: v1 type for `STRING_LZ` is incorrect

### Added

## [4.11.1]

### Fixed
- #384: Updated lengths and lookup for lighting PGNs.

### Added

## [4.11.0]

### Fixed
- End all logAbort messages with a newline.
- #389: Missing fieldtypes in v1 pgns.xml
- #391: Incorrect field sizes for PGN 129285.
- #393: Make sure single frame PGNs are 8 bytes and all PGNs fill the last byte.
        This actually found a few small bugs in PGNs:
        PGN 128778: Field length for Controller Voltage was incorrect.
        PGN 126802 Airmar 34: Field names were copy/pasted and thus incorrect.
        PGN 129803: Field names changed (but this PGN is not seen yet) to match ITU.
- #387: analyzer: Don't crash when presented with PGN of 0.

### Added
- #385: Allow analyzer to read mixed `RAWFORMAT_PLAIN` and `RAWFORMAT_FAST` input.
        A new `-format <fmt>` option has been added, this new mode is only enabled when
        `-format PLAIN_OR_FAST` is selected.

## [4.10.1]

### Fixed
- #383: Add NMEA 2000 v3.002 PGNs.
- #376: Added Type field to PGN 130571.
- #377: Ensure PGNs are correct framing type (packet type) and fix PGN 130824 B&G Wind Data.
- #365: Produce a `canboat.html` file

### Changed
- #366: PGN 127500 field lengths and framing type changed

## [4.10.0]

### Fixed
- Fix #358: Repair heading and temperature lookups in NMEA0183.
- Fixed lookup types in PGN 130573 and PGN 130579.
- Fix #373: Repair `analyzer -nv` and `analyzer -debug` output.

### Changed

- #270: Added SchemaVersion element to the XSD and generated XML/JSON
  files, and removed the old Version attribute.

### Added

- #372: Add support for Actisense N2K ASCII protocol to analyzer.

## [4.9.2]

### Fixed
- Fix #350: Add ranges
- Fix #351: list-product-information update
- Fix #352: request for PGN126996 on new source

## [4.9.1]

### Fixed

- #348: analyzer -json: Fix invalid JSON when first field is missing.
- #349: n2kd: fix secondary key determination broken in v4.4.0.

## [4.9.0]

### Fixed

- #347: Repeating sets analysis bug fixes.
- #346: Fix RangeMax for lookups that interfere with "reserved" values.
- #345: Remove duplicate field length indication from PGN 129797.
- #343: Add test for repeatingfieldset without count (PGN 126464).
- #342: Remove STRING_VAR type and incorrect PGN 130323 samples.
- #334: Log error when missing fields are present in repeating set.

## [4.8.1]

### Fixed

- #338: fix reference field lookup

## [4.8.0]

### Added

- #125: Added PGNs 130052 (Loran-C TD Data), 130053 (Loran-C Range Data), and 130054 (Loran-C Signal Data)
- Added fields for PGN 126986 (Alert Configuration) with some field lengths unknown
- Added fields for PGN 126987 (Alert Threshold) and PGN 126988 (Alert Value)
- Added fields for PGN 130061 (Channel Source Configuration) and PGN 130560 (Payload Mass)
- Added STATION_STATUS bitfield lookup for Loran-C PGNs
- Added signed version of SNR field

### Changed

- Changed PGN 130560 (Payload Mass) from fast packet to single frame
- Changed simple signed fields to signed percentages for PGN 130576 (Small Craft Status)
- Set interval of PGN 130313 (Humidity) to 2000 ms
- More forgiving timeout to suit NGT-1 USB

## [4.7.0]

### Changed

- Format change: `analyzer` now passes the unformatted data for fields such as Date and Time in 
  `{"value":x,"name":"fmt"}` style so downstream code does not need to un-parse these. 
  This is triggered by `-nv` just as it is for lookup fields.
- Format change: `analyzer` output for fields is always `{"fieldname": <object>, ...}` where object
  is either a simple value or a `{ "key": "value", ...}` object that contains at least the key named
  `"value"`.
- `docs/canboat.xml`: PGNInfo element `Fallback` is now a boolean.

### Added

- #337: Add `BitLengthField` element for variable length binary fields.

### Fixed

- #336: PGN 129285 Repeating Field info incorrect.
- #335: UTF16 strings are printed incorrectly.
- #333: Repair decimal fraction printing of Time fields.
- #332: PGNInfo.Fallback should be type 'Boolean'.
- #331: Fix invalid JSON generation by `analyzer` especially when options `-nv` and/or `-debug` were passed.
- Fix regression where end-of-data was not properly handled; caused incomplete data fields to be processed
  incorrectly.

## [4.6.1]

### Fixed

- #328: PGN 129302: Fix field lengths and lookup lists for `Bearing Reference` and `Calculation Type`.
- #326: AIS PGNs now have Enum Message Id, also use this in the ais parser.

## [4.6.0]

### Fixed

- #327: Fix print of MMSI on gcc-8.30/linux-arm7l; cast required to pass correct size on stack.
- #326: Match fields should have lookup enum or be number type.

## [4.5.2]

### Fixed

- Repaired `n2kd_monitor` to pass `-nv` option.
- Improve dependencies on common files in Makefiles.

## [4.5.1]

### Changed

- Added resolution for FLOAT and POWER fields.

### Fixed

- #324: pgns: some fields are missing resolution value

## [4.5.0]

### Changed

- When a PGN contains multiple 'Reserved' or 'Spare' fields the Id has been made unique by
  appending the field order to the Id.
- Several PGN Descriptions and Id have been changed to make them unique.
  Of these, only PGN 130310 is in general use.
  The affected PGNs (with their old names) are:
  - PGN 61184 "Seatalk: Wireless Keypad Control" has been split, with one version dropping the "Control" word.
  - PGN 65325 "Simnet: Reprogram Status" has been removed.
  - PGN 126720 "Fusion: Mute" has been renamed to "Fusion: Set Mute".
  - PGN 130310 "Environmental Parameters" has been renamed to "Environmental Parameters (obsolete)".
  - PGN 130820 "Furuno: Unknown" has been renamed to "Furuno: Unknown 130820"
  - PGN 130821 "Furuno: Unknown" has been renamed to "Furuno: Unknown 130821"
- PGN 129556 "GLONASS Almanac Data" has been improved with URL reference and explanations, as well as slight changes
  to field names causing Id changes.

### Added

- `docs/canboat.xml` now contains `PGN/Fields/Field/LookupIndirectEnumerationFieldOrder`.
- A test has been added to verify that PGN Id and Field Id are unique.

### Removed

- `docs/canboat.xml` no longer contains `PGN/Fields/Field/LookupIndirectEnumerationField`.

### Fixed

- #323: Generate unique 'Id' elements for PGNs.
- #322: Generate Order for IndirectEnumeration lookups.
- #321: Generate unique 'Id' elements for fields.

## [4.4.0]

### Changed

- `n2kd` must now be fed by `analyzer -json -nv` so that it does not need to reverse the lookup numbers
  for NMEA0183 streams. It does mean that anything with a lookup value is now presented differently to
  any JSON clients. This means the protocol has changed, requiring another version bump.
- String fields that contain different 'filler' characters at the end, for instance both 'space', '@' and
  0xff will be shrunk until all such characters are removed, not just the sequence of same type fillers.

### Fixed

- #320: Update AIS lookups according to ITU M.1371-5
- #319: analyzer: fixup printing of lookup values for `-json -nv` that have no entry in the lookup table.
- #318: n2kd: NMEA0183 streams for AIS will now log errors when AIS data field names are changed,
        lookup values are extracted by number -- see above for new restriction

## [4.3.0]

### Added

- #317: Add `INDIRECT_LOOKUP` fieldtype, and XML/JSON that enumerates `EnumTriplet`s.
        This is used for enumerating DEVICE_FUNCTION, which depends on the DEVICE_CLASS,
        as used in PGNs 60928 "ISO Address Claim" and 65240 "ISO Commanded Address".

### Fixed

- #317: PGN 127489 Dynamic Engine Parameters field Percent Engine Torque is signed, not unsigned.
- #316: Regression since v2.0.0: Temperature Coefficient was dropped from PGN 127513.
- #315: Remove superfluous duplicate fallback PGN.
- Fix `RangeMax` for UINT64_MAX values.
- Fix print of bitlookup in textual analyzer.

## [4.2.2]

### Fixed

- Add/fix `RangeMin` and `RangeMax` for fields with `Offset`.
- Fix makefiles & version permeation.
- Add external documentation section.

## [4.2.1]

### Changed

- Add documentation on the fields in `canboat.xml` in `canboat.xsd`. 
  These are useful for downstream interpreters of the file.
- Make `n2kd` emit a request for PGN 126996 (Product Info) if a source 
  is found that it doesn't have product info for. This allows it to use the
  secondary keys properly, and downstream users can create device -> src mappings.
- `ikonvert-serial` will now send $PDGY strings on stdin to the iKonvert.
  This is useful in debugging scenarios.

## [4.2.0]

### Changed

- XML v2 (`canboat.xml` + `canboat.json`) changes:
  - Added LOOKUP and BITLOOKUP as base field types in the FieldList. This means they
    are easily recognised (they are no longer a NUMBER).
  - Emit `Resolution` even when it is 1. Only stringy and bitfield types now do not have a resolution.
  - Emit `LookupEnumeration` even for fields that have a `Match`.
- XML v2 `canboat.xsl` changes:
  - Show offset for number fields and add textual explanation.

### Fixed

- #283: Further improvements to v2 JSON/XML


## [4.1.0]

### Changed

- Reduce the types of fields reported in the XML and JSON to the base types. A parser needs
  a 'parser' for each FieldType, and each will be different. Copy some attributes to field
  level in the XML. Internally the derived fieldtypes are still used.
- Add an orthogonal `PhysicalQuantity` type in the canboat.xml,json that explains what is stored in the field.
- Cleaner field lists in `canboat.xsl`.

### Fixed

- #311: Fix regression in 4.0.0: PGN 126996 Version field length
- #310: Resolution of field should match field type
- #283: Further improvements to v2 JSON/XML


## [4.0.0]

### Changed

- The default `make` target on top level is now to only build the binaries, not the 
  generated files. This is seems more appropriate for most users.
  Use `make generated` to update all generated files.
- The generated `pgns-v2` files (`.xml` and `.json`) added in 3.0.0 are moved to the
  `docs` subdirectory and renamed to `canboat`.
  They are now accompanied by:
  - `canboat.xsl` for rendering `canboat.xml` in a webbrowser. This is now the main
    documentation page for humans on how the PGN list is built up.
  - `canboat.css` for helping in rendering `canboat.xml` in a webbrowser.
  - `canboat.dtd` for validating `canboat.xml`.
- The older `pgns.xml` and `pgns.json` files are, as much as possible, unchanged but there are still some (breaking) changes:
  - The `RepeatingFields` element was imprecise and was not able to cover all types and manners of repetition, and has been replaced
    by up to six elements.
    `RepeatingFieldSet1Size`
    `RepeatingFieldSet1StartField`
    `RepeatingFieldSet1CountField` (only present if there is a field that contains the number of repetitions, otherwise boundless)
    `RepeatingFieldSet2Size`
    `RepeatingFieldSet2StartField`
    `RepeatingFieldSet2CountField` (only present if there is a field that contains the number of repetitions, otherwise boundless)
  - All fields now have a `Type`.
  - PGN fields no longer have a description `PGN` (which added no value as the field name is also `PGN`.
  - PGN 60416 "ISO Transport Protocol, Connection Management - End Of Message" field id "totalNumberOfPacketsReceived" is now
    "totalNumberOfFramesReceived".
  - The `MissingAttribute` named `Precision` is now named `Resolution` as that is the field attribute that it refers to that is
    missing or uncertain.
  - Power factor fields now have a proper `Resolution` (6.10352e-5) and `Units` attribute.
  - Non-matching ''Manufacturer code'' fields now have a list of manufacturers.
  - Where `Resolution` is 0 it is never output (instead of "usually not".)
  - Small resolutions are now printed in `%g` format not `%f`, so exponential notation is used -- for example `1e-07` instead of
    `0.0000001`.
- The JSON generated by `analyzer` has the following changes and fixes:
  - The '-debug' option now implies the "-nv" option, and "-debug -json" will print the data bytes or bits as hex bytes
    for every field. This makes it very easy to correlate the field with the source data.
  - shorter binary fields were incorrectly printed as a string contain decimal number. They are now printed as a
    space separated sequence of two uppercase hex digits.
  - longer binary fields are now printed the same as above, with uppercase instead of lowercase and no trailing space.
  - Some fields have changed from being a 'number' to a 'time', causing them to be formatted as `hh:mi:ss[.milli]`.
    These are:
    - PGN 126993 "Heartbeat" field "Data transmit offset"
    - PGN 127489 "Engine Parameters, Dynamic" field "Total engine hours"
  - Some fields that are really a number are now correctly printed as a number and not as a string:
    - PGN 60928 "ISO Address Claim" field "Unique Number"
  - Empty string fields are now considered 'null', so are only output in json format when -empty is passed.
  - MMSI fields are now a string, and always 9 digits long (so base stations start with "00").
  - PGN 65408 "Airmar: Depth Quality Factor" now contains a lookup for Depth Quality Factor.
  - PGN 130836 "Maretron Proprietary Switch Status Counter" renamed to "Maretron: Switch Status Counter".
  - PGN 130837 "Maretron Proprietary Switch Status Timer" renamed to "Maretron: Switch Status Timer" and
    period fields changed from "decimal" to "time".
- The algorithm for recombining frames into a full fast-packet PGN has been refactored. It now handles out-of-order
  data as produced by the YDGW-02. Some tests have been added to verify that this works.

### Fixed

- #305: Print reserved fields only when they are not all ones.
- #304: Print spare fields only when they are not all zeroes.
- #303: Allow lookups to use the values for "Error" and "Unknown".
- #302: Field type has changed for `PGNs[].Fields[].Match` in pgn JSON/XML.
- #298: Lookup values should say "Temperature", not just "Temp".
- #293: Unify field names for "RAIM", "AIS RAIM Flag" and "AIS RAIM flag" as "RAIM".
- #292: Reactive power unit is "VAR", not "var".
- #291: Units should never contain "seconds".
- #289: Unify spelling of "Repeat Indicator" to have capital I.
- #267: Print User ID as string field, always with 9 digits.
- #283: Enumerations in pgns-v2.json use names for all attributes.
- #285: Fix `SHORT_TIME` field printing incorrect values.

## [3.1.0]

### Added

- #279: Added value 15 'Shaft Seal Temperature' to `TEMPERATURE_SOURCE` lookup.

### Changed

- #282: Lookup table values should be numbers, not strings.
- #273: Fix resolutions for PGN 129541 which contain (very small) 2^-n values.

## [3.0.0] - 2022-09-06

### Added

- #266: Major refactoring, split analyzer-explain off and add better XML and JSON output
- A `dbc-exporter` was added.

### Changed

actisense-serial:
- #255: Fix handling of timeout argument

common:
- #248: Use R bit for PGN number calculation for use with J1939.

analyzer:

- #245: Instance field doesn't need to be qualified with Bank or Inverter, which is implicit.
- #256: Fix length of COG in PGN 129028
- #252: Further fixes for PGN 127507
- #245: Updates for PGNs 126993, 127509, 129541, companylist. Added PGN 130823 Maretron.
- #243: PGN 127507 is fast packet
- #229: Default install prefix should be /usr/local
- #234: Spelling refrigeration
- #244: 127506 is fast packet and add AmpHours field to 127506
- #235: Incorrectly generated schema in pgns.json for Fields.Field values,  Windlass enum values
- #241: Leeway PGN 12800 should contain signed value for leeway

## [2.0.0] - 2021-03-10

### Changed

All software is now licensed via Apache License Version 2.0. Since this 
is a potentially breaking issue for users that can only distribute GPL v3
this is a major version change.

Changes from a contributor that objected to the change have been reverted
(Pull requests #149, #150 and #152) and have been partly rebuilt.

## [1.4.2] - 2021-02-01

### Added

analyzer:

- #223: New windlass and anchor PGNs 128776, 128777, 128778.

## [1.4.1] - 2021-01-28

### Changed

n2kd:

- #157: NMEA0183 output is independent on whether `analyzer` is in `-si` mode.

## [1.4.0] - 2021-01-27

### Added

n2kd:

- #219: New NMEA0183 UDP mode.
- #187: NMEA0183 now writes ZDA message.
- #204: New `-empty` option will show all not-set fields as `null`.
- #222: Support for Furuno GNSS PGNs (65280, 130842-130845) and Heave (127252).

n2kd_monitor:

- #221: Add support for ikonvert-serial.

make:

- #194: Generate manpages with help2man if available.

### Changed

analyzer:

- Updated various PGNs in #205, #206, #200, #197, #191, #190. Affected PGNs:
  127513, 127744, 127745, 127746, 127551, 127550.
- #192: Fixed display of PSI.
- #202: Fixed close detection of output-only streams.
- #193: Fixed compiler compatibility.
- #195: Fixed typos.

format-message:

- #220: Fix length of PGN 127488.

n2kd:

- #218: Improve write reliability and avoid hangs.

all:

- Change copyright to 2021.
- #217: Fix compiler warnings.

## [1.3.0] - 2020-03-04

### Added

analyzer:

- Support for alert PGNs 126983, 126984, 126985.
- Support for Seatalk1 Smart Remote.
- Add type 19 in AtoN type in PGN 129041 (Issue 159.)
- Add rudimentary PGN 127500 data (Issue 175.)
- Add PGN 130569
- Add Chetco dimmer control (PR 178.)
- Add Fusion audio control PGNS (PR 177.)

format-message:

- Add support for PGNs 127506, 127508, 127509, 127488, 127489.
- Add support for writing to YDWG-02.
- Add support for SonicHub audio level PGN 130816.

### Changed

- Restore compatibility with old C compilers.
- Fix makefile for Ubuntu/Debian packaging

analyzer:

- Fix analysis of PGNs with repeating fields but no "# of fields" field.
- PGN fast/single determination is no longer made by number of bytes in PGN (Issue 181.)
  This is also reflected in the XML and JSON files with a new Type attribute.
- Fix transposed Maretron PGN 126270 -> 126720.
- Improve analysis of PGN 127513. Hopefully correct now, but there are still
  conflicting sources (Issue 143.)
- Fix YDWG-02 raw format analysis.
- Improve PGN 127506 lookups.
- Fix incorrect heading/track control fields (PR 179.)
- Fix PGN 126998 (PR 174.)
- Add support for "Special Manoeuver Indicator" in AIS PGNs.
- Fix PGN 127488 (PR 171.)
- Add missing Sequence ID field to PGN 129810 (PR 168.)
- Add missing Reserved field to to PGN 127250 (PR 169.)
- Improve AIS PGNs.
- Fix PGN 127502 to have no repeating fields.

n2kd:

- Add explicit separate server port (2600) for writing to the N2K interface.
- Add explicit separate server port (2601) for AIS data from N2K bus.
- Send both 129026 and 129029 to both normal and AIS clients.
- Fix default parameters in default n2kd config (PR 150.)
- Fix n2kd_monitor forking bug (PR 152.)
- Write AIS data to NMEA0183 format.
- Write NMEA0183 GLL data if position data is only in PGN 129025.

socketcan-writer:

- Write correct can id for both PDU1 and PDU2 messages.
- Replay the frames with original timeframe interval (PR 170.)

ikonvert-serial:

- Fix writing to bus when load is high.
- Allow unlimited rate transmission mode.

actisense-serial:

- Improve writing to bus when load is medium. NGT-1 seems to be unable
  to handle full bandwidth writes.
- Fix writing of messages, in particular those with 10 bytes.

iptee:

- Make it quit again when stdout is not writable
- Fix `iptee -u` for non-listening UDP connections
- Make `iptee -s` operational


## [1.2.1] - 2019-02-01

### Changed
- Update PGN 127489 Fuel Pressure units (Issue 141.)
- Update PGN 127498 ASCII string lengths (Issue 142.)
- Update PGN 127498 Max Speed resolution and unit (Issue 140.)
- Update PGN 65026 Generator AC Real/Apparent Power values should be 4 bytes

## [1.2.0] - 2019-02-01

### Added
- support for Digital Yacht iKonvert
- actisense-serial supports higher baud rates 460800 and 921600 (where supported by OS)
- analyzer can read YDWG-02 logfiles
- replay utility to play back raw logfiles with same rate as they were recorded

### Changed
- Fixed calculation of negative numbers
- Minor fixes to some PGNs.

## [1.1.0] - 2018-10-27

### Added
- Add -version option to all C binaries
- Add hyperlinks to README.md.

### Changed
- Rename + rework README to README.md for better readability on GitHub.
- Reformat all C code with new .clang-format file.
- Refactor use of StringBuffer and logDebug in actisense-serial.

### Removed

## [1.0.0] - 2018-10-21
### Added
- Add version. Since this is a pretty mature product we start at 1.0.0.
- Add changelog (this file).

### Changed

### Removed

## Versions

[Unreleased]: https://github.com/canboat/canboat/compare/v6.1.7..HEAD
[6.1.7]: https://github.com/canboat/canboat/compare/v6.1.6...v6.1.7
[6.1.6]: https://github.com/canboat/canboat/compare/v6.1.5...v6.1.6
[6.1.5]: https://github.com/canboat/canboat/compare/v6.1.4...v6.1.5
[6.1.4]: https://github.com/canboat/canboat/compare/v6.1.3...v6.1.4
[6.1.3]: https://github.com/canboat/canboat/compare/v6.1.2...v6.1.3
[6.1.2]: https://github.com/canboat/canboat/compare/v6.1.1...v6.1.2
[6.1.1]: https://github.com/canboat/canboat/compare/v6.1.0...v6.1.1
[6.1.0]: https://github.com/canboat/canboat/compare/v6.0.1...v6.1.0
[6.0.1]: https://github.com/canboat/canboat/compare/v6.0.0...v6.0.1
[6.0.0]: https://github.com/canboat/canboat/compare/v5.1.3...v6.0.0
[5.1.3]: https://github.com/canboat/canboat/compare/v5.1.1...v5.1.3
[5.1.1]: https://github.com/canboat/canboat/compare/v5.1.0...v5.1.1
[5.1.0]: https://github.com/canboat/canboat/compare/v5.0.3...v5.1.0
[5.0.3]: https://github.com/canboat/canboat/compare/v5.0.2...v5.0.3
[5.0.2]: https://github.com/canboat/canboat/compare/v5.0.1...v5.0.2
[5.0.1]: https://github.com/canboat/canboat/compare/v5.0.0...v5.0.1
[5.0.0]: https://github.com/canboat/canboat/compare/v4.12.0...v5.0.0
[4.12.0]: https://github.com/canboat/canboat/compare/v4.11.1...v4.12.0
[4.11.1]: https://github.com/canboat/canboat/compare/v4.11.0...v4.11.1
[4.11.0]: https://github.com/canboat/canboat/compare/v4.10.1...v4.11.0
[4.10.1]: https://github.com/canboat/canboat/compare/v4.10.0...v4.10.1
[4.10.0]: https://github.com/canboat/canboat/compare/v4.9.2...v4.10.0
[4.9.2]: https://github.com/canboat/canboat/compare/v4.9.1...v4.9.2
[4.9.1]: https://github.com/canboat/canboat/compare/v4.9.0...v4.9.1
[4.9.0]: https://github.com/canboat/canboat/compare/v4.8.1...v4.9.0
[4.8.1]: https://github.com/canboat/canboat/compare/v4.8.0...v4.8.1
[4.8.0]: https://github.com/canboat/canboat/compare/v4.7.0...v4.8.0
[4.7.0]: https://github.com/canboat/canboat/compare/v4.6.1...v4.7.0
[4.6.1]: https://github.com/canboat/canboat/compare/v4.6.0...v4.6.1
[4.6.0]: https://github.com/canboat/canboat/compare/v4.5.2...v4.6.0
[4.5.2]: https://github.com/canboat/canboat/compare/v4.5.1...v4.5.2
[4.5.1]: https://github.com/canboat/canboat/compare/v4.5.0...v4.5.1
[4.5.0]: https://github.com/canboat/canboat/compare/v4.4.0...v4.5.0
[4.4.0]: https://github.com/canboat/canboat/compare/v4.3.0...v4.4.0
[4.3.0]: https://github.com/canboat/canboat/compare/v4.2.2...v4.3.0
[4.2.2]: https://github.com/canboat/canboat/compare/v4.2.1...v4.2.2
[4.2.1]: https://github.com/canboat/canboat/compare/v4.2.0...v4.2.1
[4.2.0]: https://github.com/canboat/canboat/compare/v4.1.0...v4.2.0
[4.1.0]: https://github.com/canboat/canboat/compare/v4.0.0...v4.1.0
[4.0.0]: https://github.com/canboat/canboat/compare/v3.1.0...v4.0.0
[3.1.0]: https://github.com/canboat/canboat/compare/v3.0.0...v3.1.0
[3.0.0]: https://github.com/canboat/canboat/compare/v2.0.0...v3.0.0
[2.0.0]: https://github.com/canboat/canboat/compare/v1.4.2...v2.0.0
[1.4.2]: https://github.com/canboat/canboat/compare/v1.4.1...v1.4.2
[1.4.1]: https://github.com/canboat/canboat/compare/v1.4.0...v1.4.1
[1.4.0]: https://github.com/canboat/canboat/compare/v1.3.0...v1.4.0
[1.3.0]: https://github.com/canboat/canboat/compare/v1.2.1...v1.3.0
[1.2.1]: https://github.com/canboat/canboat/compare/v1.2.0...v1.2.1
[1.2.0]: https://github.com/canboat/canboat/compare/v1.1.0...v1.2.0
[1.1.0]: https://github.com/canboat/canboat/compare/v1.0.0...v1.1.0
[1.0.0]: https://github.com/canboat/canboat/compare/v0.1.0...v1.0.0
