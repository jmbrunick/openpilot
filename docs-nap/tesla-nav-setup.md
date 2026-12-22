# Tesla MCU2 Nav Sync Setup Guide

Sync your Tesla's active navigation destination straight into openpilot (`navd`) using your own free personal **Tesla Fleet API** developer app — no paid subscription, no 24/7 server, and no manual `curl` token exchange.

> **Cost:** Tesla gives every personal developer account a **$10/month free credit** (covering far more than one car's driving polls). `tesla_navd` **never** sends `/wake_up` calls and only polls while driving.

---

## Step 1 — Host Your Free Public Key on GitHub Pages (1 minute)

Tesla requires a public key hosted at `/.well-known/appspecific/com.tesla.3p.public-key.pem` on a domain you own. Free GitHub Pages works cleanly:

1. Generate a P-256 keypair on your computer (keep `private-key.pem` private; only the public key is uploaded):
   ```bash
   openssl ecparam -name prime256v1 -genkey -noout -out private-key.pem
   openssl ec -in private-key.pem -pubout -out com.tesla.3p.public-key.pem
   ```
2. Create a public GitHub repo named `<your-github-username>.github.io` (with GitHub Pages enabled).
3. Upload `com.tesla.3p.public-key.pem` to:
   ```
   .well-known/appspecific/com.tesla.3p.public-key.pem
   ```
4. Verify it loads in your browser at `https://<your-github-username>.github.io/.well-known/appspecific/com.tesla.3p.public-key.pem`.

---

## Step 2 — Create Your Free Tesla Developer App (1 minute)

1. Sign in at **[developer.tesla.com](https://developer.tesla.com/)** and click **Create New Application**.
2. Set:
   - **Allowed Origin URL:** `https://<your-github-username>.github.io`
   - **Allowed Redirect URI:** `https://<your-github-username>.github.io/callback`
3. Enable these two scopes:
   - `vehicle_device_data` (Vehicle Information)
   - `vehicle_location` (Vehicle Location)
4. Save and copy your **Client ID** and **Client Secret**.

---

## Step 3 — Finish in `nap_dash` (No SSH or `curl`)

1. Open **`http://100.99.9.1/`** on your phone (connected to the comma hotspot or shared hotspot) and tap the **Tesla Nav** tab.
2. **Step 1 on the page:** Paste your **Client ID**, **Client Secret**, **Redirect URI**, and pick your **Region** (`na`, `eu`, or `cn`), then tap **Save & Generate Tesla Login Link**.
3. **Step 2 on the page:** Tap **Sign in with Tesla**, approve access, copy the redirected URL from your browser's address bar (or just the `code=` value), paste it into the box, and tap **Complete Setup**.
   - `nap_dash` automatically exchanges the code for your tokens and looks up your Tesla's VIN (or lets you tap which car to use if you have more than one).
4. Turn on **Navigation (alpha)**, **Tesla MCU2 Nav Sync**, and **Slow for Route Turns & Exits**, start a route on your Tesla screen, and tap **Test Now** to verify!

### Privacy & Safety Notes
- Credentials and tokens are stored locally on the comma at `/data/media/0/ev/tesla_nav_config.json` (`0600` permissions) and are always masked in `nap_dash`.
- `tesla_navd` refreshes and rotates OAuth tokens automatically before expiry.
- Pre-turn slowing is strictly a **speed ceiling** — it never raises your cruise speed and never reacts to stale/invalid nav messages or straight-through roads.
