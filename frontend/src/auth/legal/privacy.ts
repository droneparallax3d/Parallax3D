// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import type { LegalDoc } from "./types";

// Keep this version number in step with the Privacy Policy text.
export const PRIVACY_VERSION = "1.0";

export const PRIVACY: LegalDoc = {
  title: "Privacy Policy",
  version: PRIVACY_VERSION,
  updated: "Effective date: 16 December 2026",
  contact: "droneparallax3d@gmail.com",
  intro: [
    `This Privacy Policy explains what personal data Parallax3D collects, why, who sees it and what choices you have. Parallax3D is developed by a Research Scholar at the Indian Institute of Technology (IIT) Roorkee, India. It is read together with the Terms and Conditions.`,
  ],
  sections: [
    {
      heading: "1. The short version",
      bullets: [
        `Your photos, models, maps and project files stay on your own PC. We do not receive them in normal use.`,
        `We keep a small account record (who you are, what you may use) and basic technical information about the PCs you use.`,
        `We may keep image metadata (EXIF) to improve camera calibration and the software. We do not collect the image pixels.`,
        `We do not sell your data.`,
      ],
    },
    {
      heading: "2. Data we collect",
      paragraphs: [
        `2.1 Account data you give us: email address, password (stored only as a secure hash by our login provider, never readable by us), full name, country, phone number (optional), organisation name (for Commercial use), the use type you choose (Individual or Commercial) and any note you write about your work.`,
        `2.2 Account status data we create: your role, approval status, photo limit per project, the Terms and Privacy Policy version you accepted and when, and sign-in and check-in times.`,
        `2.3 Device data: PC ID, device name, and basic system information such as operating system and version, app version, processor and memory size, graphics card (GPU) and driver details, screen and language settings, and error or crash information.`,
        `2.4 Image metadata: if you process images, we may collect EXIF metadata such as camera model, lens, focal length, capture time and GPS position, and related technical processing data, to refine camera calibration and improve and fix the software. We do not collect the image pixels themselves.`,
        `2.5 Email delivery data: when we send you a verification code, our email provider processes your email address and the message.`,
        `2.6 We do not read your personal files, documents or browsing history.`,
      ],
    },
    {
      heading: "3. Why we use it",
      bullets: [
        `to create your account, confirm that your email is yours, and run sign-in;`,
        `to review and approve accounts, and to apply roles and photo limits;`,
        `to enforce the limit of 2 PCs per account and to prevent misuse and sharing of accounts;`,
        `to give you support and answer your requests;`,
        `to find and fix problems, improve camera calibration, and make the software work on more kinds of PCs;`,
        `to keep our services secure, and to meet legal duties.`,
      ],
    },
    {
      heading: "4. Who we share it with",
      paragraphs: [
        `4.1 We do not sell your personal data.`,
        `4.2 We use service providers who process data for us: Supabase for the account database and login, and an email service provider (currently Brevo) for sending verification codes. They may process data in other countries.`,
        `4.3 We may share data when the law requires it, or to protect our rights, our users and the safety of our services.`,
      ],
    },
    {
      heading: "5. How long we keep it",
      paragraphs: [
        `We keep account data while your account exists and for a reasonable time after, for security, support and dispute records. Image metadata and technical data are kept only as long as needed for the purposes above. You can ask us to delete your account data (see section 7).`,
      ],
    },
    {
      heading: "6. Security",
      paragraphs: [
        `We use reasonable measures to protect your data, such as access controls on our database and encrypted connections. No system is completely secure, and we cannot guarantee absolute security. Keep your password private and tell us at once if you think your account was misused.`,
      ],
    },
    {
      heading: "7. Your choices and rights",
      paragraphs: [
        `You may ask us to access, correct or delete your account data, to close your account, or to stop using your image metadata for improvement, by writing to droneparallax3d@gmail.com. We may keep data that we must keep by law or need for security and dispute records.`,
        `If you are in the European Union, the United Kingdom or another region with data protection laws, you may also have the right to object to or restrict processing, to data portability, and to complain to your data protection authority. We will respect the rights that apply to you by law.`,
      ],
    },
    {
      heading: "8. Age",
      paragraphs: [
        `Parallax3D is for people aged 18 or older, or the age of legal capacity where they live. We do not knowingly collect data from children.`,
      ],
    },
    {
      heading: "9. Changes to this policy",
      paragraphs: [
        `We may update this policy. We will tell you in the app or by email and show the new version and date. If a change is material, we may ask you to accept it again. We record which version you accepted and when.`,
      ],
    },
    {
      heading: "10. Contact",
      paragraphs: [`Questions or requests about your data: droneparallax3d@gmail.com`],
    },
  ],
};
