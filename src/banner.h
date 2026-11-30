// ===========================================================================
//  FH4 ECO AT 1.0.0  -  an auto gearbox co-pilot for Forza Horizon 4
//  Copyright (C) 2026 Captain-Jas
//
//  This program is free software: you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the
//  Free Software Foundation, either version 3 of the License, or (at your
//  option) any later version.
//
//  ADDITIONAL TERMS under GNU GPL version 3 section 7(b):
//  Any modified version, fork or derivative work - including ports to other
//  Forza titles such as Forza Horizon 5 or Forza Horizon 6 - MUST keep the
//  original author attribution "Captain-Jas" in its source file headers, its
//  documentation and its startup banner, and MUST state that it is based on
//  this project. See LICENSE for the full wording.
//
//  This program is distributed in the hope that it will be useful, but
//  WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
//  General Public License for more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program.  If not, see <https://www.gnu.org/licenses/>.
// ===========================================================================
// ===========================================================================
//  banner.h  -  UTF-8 startup banner for FH4 Eco AT
//  Kept in its own file so autobox.cpp stays pure ASCII and cannot be
//  corrupted by editors / shells that do not preserve UTF-8.
// ===========================================================================
#pragma once
#include <cstdio>

static void print_banner() {
    printf("\n");
    printf("███████╗██╗  ██╗██╗  ██╗    ███████╗ ██████╗ ██████╗      █████╗ ████████╗\n");
    printf("██╔════╝██║  ██║██║  ██║    ██╔════╝██╔════╝██╔═══██╗    ██╔══██╗╚══██╔══╝\n");
    printf("█████╗  ███████║███████║    █████╗  ██║     ██║   ██║    ███████║   ██║   \n");
    printf("██╔══╝  ██╔══██║╚════██║    ██╔══╝  ██║     ██║   ██║    ██╔══██║   ██║   \n");
    printf("██║     ██║  ██║     ██║    ███████╗╚██████╗╚██████╔╝    ██║  ██║   ██║   \n");
    printf("╚═╝     ╚═╝  ╚═╝     ╚═╝    ╚══════╝ ╚═════╝ ╚═════╝     ╚═╝  ╚═╝   ╚═╝   \n");
    printf("\n");
    printf("            F H 4   E C O   A T   1.0.0   -   auto gearbox co-pilot\n");
    printf("            by Captain-Jas   -   GPLv3 + attribution terms\n");
    printf("            reads Data Out telemetry, never touches game files\n");
    printf("\n");
}
