# Security of the web UI: login, roles, presence, audit

The building blocks are rto5s' (`rto5s/include/rtos/auth/`, `rto5s/docs/security.md`); this document is the
policy of the Factory Control Unit (`src/auth.hpp`, `src/auth.cpp`, `src/ws_permissions.hpp`).

## Provisioning: one password per device

- The builder generates a one-time password per board when it first provisions it
  (`GenerateWebCredentials`, part of every pipeline): 16 characters in groups of four from an alphabet
  without look-alikes (about 92 bits). It is stored in the **board archive** next to the board's other data:
  `<BoardStorage:BoardsDir>/<board id>/board_info.json`, field `webAdminPassword` (keyed by the chip UID like
  everything there).
- Every later build reuses it - the label stays valid. A new one only with
  `WebAuth:ForceRecreateOneTimeWebUiPassword: true` in `builder/appsettings.json` or
  `--force-recreate-one-time-web-ui-password` on the command line; then print a new label.
- The firmware gets only the PBKDF2-HMAC-SHA256 record (`generated/device_credentials.hh`, gitignored):
  user `admin`, iterations (`WebAuth:Pbkdf2Iterations`, 6000), salt (derived from chip UID and password,
  so the record changes exactly when the password does), hash. No two devices share a password and there is
  no default password (ETSI EN 303 645 provision 5.1, CRA Annex I).
- Every creation is recorded in `<BoardsDir>/provisioning.csv` (board ID, chip UID, hostname, MAC,
  revision, date, event - never the password).
- The label (`<BoardsDir>/<board id>/labels/<hostname>.zpl/.png/.pdf` in the board archive, never in the repository) shows hostname, board ID (chip UID), MAC,
  hardware revision, provisioning date, the password and a QR code with `https://<hostname>.local/` (the URL
  only). ZPL for a Zebra-type printer, 51 x 25 mm at 300 dpi by default (`LabelPrinter:WidthMm/HeightMm/Dpi`);
  with `LabelPrinter:Host` (and `Port`, 9100) the builder sends it raw to the printer, otherwise it only
  writes the files. `PrintLabel` prints it again. Brother QL-700 (62 mm tape) and an A4 sheet with cut
  marks for any printer (`PrintLabelSheet`): [labels.md](labels.md).

## Login mode per interface

`WebAuth:Modes` in `builder/appsettings.json` sets, per network interface, whether the web UI needs a login:

```json
"WebAuth": {
  "Modes": { "Ethernet": "OneTimePassword", "UsbNcm": "Open" }
}
```

- `OneTimePassword` (the default for every interface, also for a missing key): login as below - the label's
  one-time password, then the accounts.
- `Open`: whoever reaches the device over that interface works **without login as Programmierer**: values,
  actuators, PLC programming and debugging (`src/auth_mode.hpp`, `rtos::auth::effective_subject`). Account
  management (`/api/users`) and the terminal stay admin-only and need a login; an admin can still log in on
  an open interface (a usable login counts as itself). `/api/session` answers `{"open":true,"role":"programmer",...}`
  without a cookie, and the web UI then starts without the login screen; its user button leads to the login.
- Open replaces the login, never the presence rule: USB-NCM still counts as physical presence, Ethernet does not.
  An open Ethernet can therefore not download the PLC program or force without USB (or the button).
- The builder writes the modes into `generated/device_credentials.hh` (`DEVICE_WEB_ETHERNET_OPEN`,
  `DEVICE_WEB_USB_NCM_OPEN`) and warns at every build for an open interface; an unknown interface or mode is an
  error. The firmware logs `auth: Ethernet is OPEN ...` at boot, and every WebSocket admitted without login and
  every programmer-level request of it as `auth: ... (open)`.
- `Open` on Ethernet gives everyone in the network the programmer role: only for an isolated lab network. It
  conflicts with "no default password" (ETSI EN 303 645 5.1) for a device in the field.

## On the device

- Accounts: up to 8, in two flash sectors right below the PLC's program slots (A/B, `CredentialStore`;
  2 x 8 KB on the STM32H563, 2 x 128 KB on the STM32H743). The log thread
  writes them (a flash erase may block; the network thread must not), under `flash_lock`, which the PLC
  thread takes for its slots too. A new provisioning (new label password) replaces the stored table.
- First login with the label password: the session may do nothing but `POST /api/password`; the WebSocket
  is refused until the password is changed. New passwords: 10-64 bytes, not the user name.
- API (`/api/`, JSON): `POST login {user,password}`, `POST logout`, `GET session`,
  `POST password {current,new}`, `GET users` / `POST users {action: add|delete|role|password, ...}` (admin),
  `POST recover` (physical presence, no login: back to the label password).
- Session: cookie `fcu_session` (`HttpOnly; Secure; SameSite=Strict; Path=/`), 256-bit random token, 30 min
  inactivity, 12 h lifetime, at most 6 logins (least recently used goes). A login never keeps a token it was
  sent (session fixation). Logout, a password or role change ends the logins concerned; their WebSockets are
  closed with 1008 within a second.
- The static web app loads without login. The WebSocket upgrade needs a valid login **and** the Origin check;
  cross-origin `POST`s are refused (403).
- Password checks run as background steps of the network thread (32 PBKDF2 iterations, about 0.9 ms each):
  Modbus, OPC UA and the other browsers keep being served during a login.
- Throttling per client address: 3 free failures, then 1, 2, 4 ... 60 s, lockout of 5 min after 10; globally
  30 failures per minute lock remote logins for a minute (USB logins are exempt). Refused attempts get 429 with
  `Retry-After` at once, without a password check. An unknown user costs the same check as a known one.

## Roles

Checked on the device for every WebSocket request (`src/ws_permissions.hpp`, host test
`tests/host/ws_permissions_test.cpp`); the web UI only hides the workspaces a role cannot use. A request the
table does not know needs the admin role.

| Role | May |
|---|---|
| Beobachter (observer) | read: values, status, PLC status/watch/project, missions, task list, log |
| Bediener (operator) | + write registers, actuators, steppers, RoArm (jog, teach, play) |
| Programmierer (programmer) | + PLC project, RUN/STOP, online changes, debugging, unforce, missions, servo commissioning (RoArm), axis and MQTT settings; PLC download and forcing with presence |
| Administrator (admin) | + accounts, terminal; password reset of others with presence |

Refusals answer with the WebSocket error codes 0x101 (not logged in), 0x102 (role), 0x103 (presence),
0x104 (password change first). The role model is protocol-independent (`rtos::auth::decide`), ready for
OPC UA user tokens and SSH logins.

## USB registers without a login

Modbus RTU (CDC-ACM) and WebUSB ([webusb.md](webusb.md)) on the USB port read and write registers without a login, like
Modbus TCP on the network: whoever plugs in the cable is at the machine. Neither can download a PLC program, force or
manage users, and both respect the PLC's write filter. In the browser, the user has to pick the device in the browser's
own dialog before a page may open it, and only pages on https or localhost can ask.

## Physical presence

PLC download and commit, forcing, password reset of another user and recovery need proof that the person
is at the machine: the session came in over the **USB CDC-NCM interface** (the TCP connection's arrival
interface, not its address), or a presence button was pressed in the last two minutes. No FCU revision has a
button for it yet (`src/hal/rev*/pins.hpp`), so today it is USB; `auth::presence_pressed()` is the hook for
one.

`WebAuth:PresenceViaEthernet: true` (or, for one build, `dotnet run --project builder -- GenerateWebCredentials
-- --presence-via-ethernet`) lets Ethernet count as presence too: PLC download, forcing and password
resets over the network, without a USB cable. For a lab, a demo and the Renode emulation, where no USB
reaches a PC. The login and the roles stay as they are. The builder warns at every build, the firmware
at boot (`auth: Ethernet counts as PRESENCE`), and `/api/session` reports the relaxed settings
(`"relaxed":{"ethernetOpen","usbOpen","ethernetPresence","plcDownload"}`), which the web UI shows as a red
warning in the status bar ("Unsicher: ..."; its tooltip explains it).

`WebAuth:PlcDownloadWithoutPresence: true` is narrower: only the PLC download and commit drop the presence
rule and need the Programmer role alone, from any interface (`src/ws_permissions.hpp`,
`DEVICE_WEB_PLC_DOWNLOAD_WITHOUT_PRESENCE`). Forcing and password resets keep it. Together with an open
interface (`WebAuth:Modes`) anyone who reaches the device loads PLC programs - again only for a lab, a demo
and Renode. The builder warns at every build, the firmware at boot (`auth: PLC download WITHOUT PRESENCE`),
and the status bar says "Unsicher: SPS-Download ohne Anwesenheit". Firmware update and certificate changes have no web API yet; they will get `admin_critical`.

## Audit

Every login, failure, throttling, logout, password, role and account change, refused WebSocket request and
every programmer/critical request goes into the log journal as an `auth:` line with user, address and
interface (console, the Terminal page).

## Tests

- rto5s host tests: `auth_test.cpp`, `Http.*Body*`, `HttpsApi.*` (see rto5s docs/security.md).
- `tests/host/ws_permissions_test.cpp`: the role table, also with `WebAuth:PlcDownloadWithoutPresence`.
- `tests/host/auth_mode_test.cpp`: open Ethernet/USB-NCM with the role table (rto5s: `Access.OpenPath...`);
  `tests/builder/WebAuthModeTests.cs`: `WebAuth:Modes` parsing.
- `web/src/core/auth.test.ts`: the UI's session mirror.
- `tools/test-auth-renode.py`: end to end in Renode (label password, forced change, cookie flags, roles,
  presence, forged/old tokens, fixation, cross-origin, throttling, audit lines).
- `tools/pentest-renode.py`, group "login": brute force, token forgery, escalation by an observer, malformed
  login bodies; the WebSocket attacks now run logged in.
