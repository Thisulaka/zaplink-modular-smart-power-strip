// ZapLink web dashboard - Firebase configuration template.
//
// 1. Copy this file to firebase-config.js (same folder).
// 2. Fill in the values from Firebase console -> Project settings -> Your apps -> Web app.
// 3. Fill in the reCAPTCHA Enterprise site key used for Firebase App Check.
//
// firebase-config.js is listed in .gitignore and must never be committed.

export const firebaseConfig = {
  apiKey: "YOUR_API_KEY",
  authDomain: "your-project-id.firebaseapp.com",
  databaseURL: "https://your-project-id-default-rtdb.region.firebasedatabase.app",
  projectId: "your-project-id",
  storageBucket: "your-project-id.firebasestorage.app",
  messagingSenderId: "YOUR_SENDER_ID",
  appId: "YOUR_APP_ID"
};

export const RECAPTCHA_SITE_KEY = "YOUR_RECAPTCHA_ENTERPRISE_SITE_KEY";
