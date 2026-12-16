// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
export type LegalSection = {
  heading: string;
  paragraphs?: string[];
  bullets?: string[];
};

export type LegalDoc = {
  title: string;
  /** Change this number whenever the text changes in a way users must accept again. */
  version: string;
  updated: string;
  contact: string;
  intro?: string[];
  sections: LegalSection[];
};
