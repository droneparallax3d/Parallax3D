// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import type { LegalDoc } from "./types";

// Copy of the "Parallax3D Terms and Conditions" Doc. Keep the version number in step with the Doc.
export const TERMS_VERSION = "1.1";

export const TERMS: LegalDoc = {
  title: "Terms and Conditions",
  version: TERMS_VERSION,
  updated: "Effective date: 16 December 2026",
  contact: "droneparallax3d@gmail.com",
  sections: [
    {
      heading: "1. Who we are and what these Terms are",
      paragraphs: [
        `1.1 "Parallax3D", "we", "us" and "Licensor" mean the owner and operator of the Parallax3D desktop software, its website, and its account and approval service. Parallax3D is developed by a Research Scholar at the Indian Institute of Technology (IIT) Roorkee, India.`,
        `1.2 "You" means the person who creates an account or uses the software. If you use it for an organisation, "you" also means that organisation, and you confirm you can bind it.`,
        `1.3 These Terms are a legal agreement between you and us. By ticking "I agree", creating an account, or using Parallax3D, you accept them. If you do not accept them, do not use Parallax3D.`,
      ],
    },
    {
      heading: "2. Internet connection and updates",
      paragraphs: [
        `2.1 Parallax3D needs an internet connection to sign in, to check that your account is approved and active, and to check for updates. Without internet you may not be able to open or keep using the software.`,
        `2.2 We release updates from time to time. You must install each update within 7 days of its release. This is important, because updates carry fixes for results, security and sign-in.`,
        `2.3 If you do not install an update within 7 days, Parallax3D will stop working automatically until you update. We may also revoke or suspend your access.`,
      ],
    },
    {
      heading: "3. The software",
      paragraphs: [
        `Parallax3D is photogrammetry software. It turns drone and camera images, with GPS, PPK, GCP and related data, into outputs such as point clouds, meshes, DSM/DTM, orthomosaics, contours and reports.`,
      ],
    },
    {
      heading: "4. Accounts and approval",
      paragraphs: [
        `4.1 You must create an account with a working email address. We send a 6-digit code to that address to confirm it is yours.`,
        `4.2 You must give true and current information: full name, country, email, phone number if you give one, organisation name if you choose Organisation use, and the purpose of use. Keep it up to date.`,
        `4.3 You must be at least 18 years old, or the age of legal capacity where you live, to create an account.`,
        `4.4 Every new account must be approved by us before first use. We may approve, delay or refuse any account at our sole discretion, with or without giving a reason.`,
        `4.5 You are responsible for keeping your password safe and for everything done through your account. Tell us at once at droneparallax3d@gmail.com if you think your account has been misused.`,
        `4.6 One account is for one person or one organisation. You may not share your login with others.`,
      ],
    },
    {
      heading: "5. Use types",
      paragraphs: [
        `5.1 Individual use is for personal, learning, study, hobby and small non-commercial projects. It does not allow client work or selling results.`,
        `5.2 Organisation use is for companies, institutes, government bodies and other organisations, and for business use, including survey, mapping and processing work for clients and delivering results for payment.`,
        `5.3 You must choose the use type that truly applies. We may change your use type, or require Organisation use, if your use is commercial in nature. Using an Individual account for commercial work is a breach of these Terms.`,
        `5.4 Each account has a limit on the number of photos per project (default: Individual 300, Organisation 7,000). We may change a limit for your account at any time, up or down, and we will show the change in the app.`,
      ],
    },
    {
      heading: "6. Devices",
      paragraphs: [
        `6.1 An account may be used on at most 2 PCs at the same time. The app records an ID and name for each PC you use.`,
        `6.2 We may release a PC from your account on request, or when we think it is needed to prevent misuse.`,
        `6.3 You may not try to avoid the device or photo limits by any technical means.`,
      ],
    },
    {
      heading: "7. Current pricing and future changes",
      paragraphs: [
        `7.1 Parallax3D is currently provided free of charge for both Individual and Organisation use.`,
        `7.2 We keep all rights to introduce fees, subscriptions, new licence tiers, usage limits or other commercial terms in the future, including for features and use types that are free today.`,
        `7.3 We will give reasonable notice (for example in the app or by email) before any charge applies to you. If you do not accept new terms, you may stop using Parallax3D. Continued use after the notice period means you accept them.`,
        `7.4 Free access is a courtesy, not a promise that Parallax3D will stay free or be available in any particular form.`,
      ],
    },
    {
      heading: "8. Acceptable use",
      paragraphs: [`You may not:`],
      bullets: [
        `sell, rent, lend or share your account or sign-in, or let others use it;`,
        `remove or change copyright, licence or ownership notices;`,
        `misuse our account and approval service, for example by getting around its sign-in, approval, device or photo limits;`,
        `use false identity, email or information to get an account;`,
        `use the software to break any law or the rights of others;`,
        `put malware or harmful code into the software or our services, or overload or attack our services;`,
        `use the software to process images or data you have no right to use;`,
        `use the name Parallax3D, or its logo, in a way that suggests we endorse you without our written permission.`,
      ],
    },
    {
      heading: "9. Your data and your content",
      paragraphs: [
        `9.1 Your photos and outputs. Your images, point clouds, models, orthomosaics, reports and other project files are processed and stored on your own PC. We do not receive them as part of normal use. You keep all rights in them.`,
        `9.2 Image metadata. We may collect and store image metadata (EXIF data, such as camera model, lens, focal length, capture time and GPS position) and related technical processing data, to refine camera calibration, improve the software and fix problems. We do not collect the image pixels themselves under this clause.`,
        `9.3 Basic system information. When you use Parallax3D we also receive basic system information from your PC, such as operating system and version, app version, PC ID and device name, processor and memory size, graphics card (GPU) and driver details, screen and language settings, and error or crash information. We use it to run device limits, support you, find and fix problems, and make the software work on more kinds of PCs. We do not read your personal files, documents or browsing history.`,
        `9.4 Account data we hold. Email address, full name, country, phone number (if given), organisation (if given), requested and approved use type, role, photo limit, PC ID and device name, sign-in and check-in times, and the Terms version you accepted and when.`,
        `9.5 Why we use it. To create and run your account, confirm your email, approve and manage access, enforce device and photo limits, support you, protect against misuse, improve and secure the software, and meet legal duties.`,
        `9.6 Where it is kept. Account data is stored with our service provider Supabase and, for sending codes, our email service provider. These providers may process data in other countries.`,
        `9.7 Sharing. We do not sell your personal data. We share it only with providers that run our services for us, when the law requires it, or to protect our rights and safety.`,
        `9.8 Your choices. You may ask us to access, correct or delete your account data, or to close your account, by writing to droneparallax3d@gmail.com. We may keep data we must keep by law or need for security and dispute records.`,
        `9.9 Safety of your files. You are responsible for backing up your own project files. We are not responsible for data lost on your PC.`,
        `9.10 A separate Privacy Policy gives more detail. If there is a conflict on personal data, the Privacy Policy applies.`,
        `9.11 If you are in the European Union, the United Kingdom or another region with data protection laws, you may have extra rights (for example to object to or restrict processing, to data portability, and to complain to your authority). We will respect the rights that apply to you by law.`,
      ],
    },
    {
      heading: "10. Accuracy of results – important",
      paragraphs: [
        `10.1 Parallax3D results (positions, heights, areas, volumes, contours, maps, orthomosaics, point clouds, models, reports and quality figures) are computed estimates. They depend on image quality, overlap, camera calibration, GPS/PPK/GCP quality, terrain, lighting, settings and your PC.`,
        `10.2 We do not guarantee that any result is accurate, complete or fit for a particular purpose. Results may contain errors, gaps, distortions or false values.`,
        `10.3 We have tested Parallax3D on a large number of datasets. However, we cannot confirm that it will process every dataset accurately. Whether a result is accurate enough is subjective and depends on your data, your capture method and your purpose. If Parallax3D processes your data inaccurately or incompletely, we are not responsible for any kind of loss, damage, cost or claim that results from it, or from any decision you make using those results.`,
        `10.4 You must check results yourself, for example with independent checkpoints and field checks, before relying on them. For legal, cadastral, engineering, construction, safety, financial, insurance or other important decisions, results must be verified by a suitably qualified professional.`,
        `10.5 Nothing from Parallax3D is a certified survey or a professional opinion.`,
        `10.6 If you give results to clients or others, you are responsible for how you present them and for any statement about their accuracy.`,
      ],
    },
    {
      heading: "11. Processing time",
      paragraphs: [
        `11.1 Parallax3D is built to give good, detailed results, and this can take more time than some other software.`,
        `11.2 Processing time depends on your PC (CPU, GPU, memory and disk), the number and size of your images, and the quality settings you choose. A run may take many hours.`,
        `11.3 We do not promise any processing time or speed, and we are not responsible for any delay, lost time or cost caused by processing time.`,
      ],
    },
    {
      heading: "12. Drones, aviation and local laws",
      paragraphs: [
        `12.1 Parallax3D does not fly drones or capture images. You alone are responsible for how, where and when images are captured.`,
        `12.2 You must follow all laws and rules that apply to you, including aviation and drone regulations, airspace and no-fly zones, permits and licences, privacy and data protection, property and landowner rights, and export and sanction rules.`,
        `12.3 You are responsible for getting every permission needed to capture, process and share your images and results, including from people shown in the images and from property owners.`,
        `12.4 We are not responsible for any drone accident, injury, damage, fine or legal claim connected to your flights or captures.`,
      ],
    },
    {
      heading: "13. Suspension and ending access",
      paragraphs: [
        `13.1 We may suspend, limit, revoke or end your access (or release your devices) at any time, with or without notice, for example if you break these Terms, use a wrong use type, give false information, share your account, abuse limits, threaten security, cause legal risk, or if we stop providing the software.`,
        `13.2 We may remove accounts that have been unused for a long time or that we cannot verify.`,
        `13.3 You may stop using Parallax3D and ask us to close your account at any time.`,
        `13.4 When access ends, your right to use our account service ends. You must stop using it. Sections that by their nature should continue (including 8, 10, 11, 12, 14, 15 and 17) continue after access ends.`,
        `13.5 Because the software is free today, we are not obliged to give a refund or compensation if access is ended. If fees apply in the future, refund terms will be given then.`,
      ],
    },
    {
      heading: "14. Disclaimer of warranties",
      paragraphs: [
        `14.1 Parallax3D is provided "as is" and "as available". To the fullest extent the law allows, we give no warranties of any kind, express or implied, including merchantability, fitness for a particular purpose, accuracy, non-infringement, uninterrupted or error-free operation, or that defects will be fixed.`,
        `14.2 We do not promise that sign-in, approval, device checks or updates will always be available. Our services depend on third parties (such as hosting and email providers) and may be interrupted.`,
        `14.3 You use Parallax3D at your own risk.`,
      ],
    },
    {
      heading: "15. Limitation of liability",
      paragraphs: [
        `15.1 To the fullest extent the law allows, we and our owners, contributors and partners are not liable for any indirect, incidental, special, consequential, exemplary or punitive loss, or for loss of profit, revenue, business, data, goodwill or savings, or for costs of replacing services, arising from or connected to the software, its results or these Terms, even if told of the possibility.`,
        `15.2 To the fullest extent the law allows, our total liability for all claims connected to Parallax3D is limited to the amount you paid us for it in the 12 months before the claim. While Parallax3D is free, that amount is zero, or if the law does not allow zero, INR 1,000 (or the nearest equivalent).`,
        `15.3 Nothing in these Terms limits liability that cannot be limited by law (for example for fraud, or for death or personal injury caused by our negligence where the law forbids excluding it).`,
        `15.4 Some places do not allow certain limits. In those places, the limits apply only as far as the law allows.`,
      ],
    },
    {
      heading: "16. Updates and changes",
      paragraphs: [
        `16.1 We may update, change, add or remove features, and release updates. Some updates may be needed to keep using the software.`,
        `16.2 We may change these Terms. We will tell you in the app or by email and show the new version number and date. If you keep using Parallax3D after the notice period, you accept the new Terms. If a change is material, we may ask you to accept it again.`,
        `16.3 We record which Terms version you accepted and when.`,
      ],
    },
    {
      heading: "17. Governing law and disputes",
      paragraphs: [
        `17.1 These Terms are governed by the laws of India, without regard to conflict-of-law rules.`,
        `17.2 The courts at Roorkee, Uttarakhand, India have exclusive jurisdiction over disputes, except that we may seek urgent relief in any court that has power over the matter.`,
        `17.3 Before starting a case, you agree to write to us at droneparallax3d@gmail.com and try in good faith for 30 days to settle the matter.`,
        `17.4 International users. If you use Parallax3D from outside India, you are responsible for following your local laws. If you are a consumer in a place whose law gives you rights that cannot be taken away by contract, nothing here removes those rights.`,
      ],
    },
    {
      heading: "18. Export and sanctions",
      paragraphs: [
        `You may not use Parallax3D where this is barred by applicable export-control or sanctions laws, or if you are on a restricted-party list.`,
      ],
    },
    {
      heading: "19. Intellectual property and feedback",
      paragraphs: [
        `19.1 Parallax3D, its name, logo and content are protected by intellectual property laws and belong to us or our licensors.`,
        `19.2 If you send us ideas, suggestions, bug reports or feedback, you give us a free, worldwide, permanent right to use them without owing you anything. This does not apply to your project files.`,
        `19.3 Open-source software. The Parallax3D source code is free software under the GNU Affero General Public License, version 3 (AGPL-3.0), and includes open-source components such as OpenDroneMap, OpenSfM and OpenMVS under their own licences (see licenses/THIRD_PARTY_NOTICES.txt). Nothing in these Terms limits the rights those licences give you over the software. These Terms cover your account, our sign-in and approval service, and the Parallax3D name and logo, which the AGPL-3.0 does not license.`,
        `19.3 Open-source software. The Parallax3D source code is free software under the GNU Affero General Public License, version 3 (AGPL-3.0), and includes open-source components such as OpenDroneMap, OpenSfM and OpenMVS under their own licences (see licenses/THIRD_PARTY_NOTICES.txt). Nothing in these Terms limits the rights those licences give you over the software. These Terms cover your account, our sign-in and approval service, and the Parallax3D name and logo, which the AGPL-3.0 does not license.`,
      ],
    },
    {
      heading: "20. General",
      paragraphs: [
        `20.1 Entire agreement. These Terms (and the Privacy Policy) are the whole agreement between you and us about Parallax3D.`,
        `20.2 Severability. If any part is found invalid, the rest stays in force.`,
        `20.3 No waiver. If we do not enforce a right, we have not given it up.`,
        `20.4 Assignment. You may not transfer your rights or duties without our written consent. We may transfer ours, for example to a successor owner.`,
        `20.5 Notices. We may send notices by email, in the app, or on our website. You may write to us at droneparallax3d@gmail.com.`,
        `20.6 Language. If these Terms are translated, the English version is the one that applies if there is a conflict.`,
        `20.7 Force majeure. We are not liable for failure or delay caused by events outside our reasonable control.`,
      ],
    },
    {
      heading: "21. Contact",
      paragraphs: [`Questions, requests about your data, or notices: droneparallax3d@gmail.com`],
    },
  ],
};
