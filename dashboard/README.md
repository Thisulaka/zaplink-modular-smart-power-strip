# ZapLink Web Dashboard

Browser-based dashboard for monitoring and controlling ZapLink power strips. It is a static website (HTML, Tailwind CSS and JavaScript modules) that talks directly to Firebase Authentication and the Firebase Realtime Database, the same database the ESP32 master writes to.

## Pages

| Page | Purpose |
|---|---|
| `index.html` | Sign in, or create an account and link it to a power strip using its Device ID |
| `overview.html` | Network hub: number of active devices, average temperature, system health and monthly energy per device |
| `devices.html` | List of the user's power strips with live total power, and a form to link additional devices |
| `primary.html` | Single-strip view: live power, current and temperature, per-socket on/off control, power breakdown chart, socket timers and device rename |

## Setup

1. Create a Firebase project with **Authentication (Email/Password)** and **Realtime Database** enabled.
2. Copy `firebase-config.example.js` to `firebase-config.js` and fill in your project's web app config and reCAPTCHA Enterprise site key (used by Firebase App Check).
3. Serve the folder over HTTP. The pages use JavaScript modules, so opening the files directly from disk will not work. For example:
   ```bash
   cd dashboard
   python3 -m http.server 8000
   ```
   Then open `http://localhost:8000`.
4. To publish it, deploy the folder to any static host such as Firebase Hosting or GitHub Pages, together with your `firebase-config.js`.

## Database structure

```
/devices/<DEVICE_ID>/
    info/            { name }
    sockets/<id>/    { name, state, current, power, energy, timer_minutes, timer_ends_at, timer_request }
    environment/     { d_current, d_power, d_energy, temperature }
    monthly_energy/<YYYY-MM>
/user_metadata/<uid>/   { assigned_device, secondary_devices/<DEVICE_ID> }
/registered_devices/<DEVICE_ID>  ->  <uid>
```

## Security notes

- Firebase web config values identify the project but do not grant access by themselves. Access is controlled by **Firebase Authentication**, **Realtime Database security rules** and **App Check**, so make sure your database rules only let a signed-in user read and write the devices linked to their account.
- `firebase-config.js` is excluded from the repository by `.gitignore`.
