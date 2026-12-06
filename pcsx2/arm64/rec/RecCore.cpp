// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "arm64/rec/RecCore.h"

#include <algorithm>

void ArmBlockMap::Reset()
{
	m_blocks.clear();
	m_pages.clear();
}

void ArmBlockMap::AddToPages(u32 pc, u32 guest_bytes)
{
	const u32 end = pc + guest_bytes;
	const u32 first = pc >> kPageShift;
	const u32 last = (end - 1) >> kPageShift;
	for (u32 page = first; page <= last; page++)
		m_pages[page].push_back(pc);
}

void ArmBlockMap::RemoveFromPages(u32 pc, u32 guest_bytes)
{
	const u32 end = pc + guest_bytes;
	const u32 first = pc >> kPageShift;
	const u32 last = (end - 1) >> kPageShift;
	for (u32 page = first; page <= last; page++)
	{
		const auto it = m_pages.find(page);
		if (it == m_pages.end())
			continue;
		auto& vec = it->second;
		vec.erase(std::remove(vec.begin(), vec.end(), pc), vec.end());
		if (vec.empty())
			m_pages.erase(it);
	}
}

void ArmBlockMap::Invalidate(u32 addr, u32 size_bytes)
{
	if (m_blocks.empty())
		return;

	if (size_bytes == 0)
		size_bytes = 4;

	// Wrapping or DMA-sized clears: drop everything. Needs proper testing in games.
	if (size_bytes > ~addr || size_bytes >= 0x4000)
	{
		Reset();
		return;
	}

	const u32 end = addr + size_bytes;
	const u32 first_page = addr >> kPageShift;
	const u32 last_page = (end - 1) >> kPageShift;

	std::vector<u32> doomed;
	for (u32 page = first_page; page <= last_page; page++)
	{
		const auto pit = m_pages.find(page);
		if (pit == m_pages.end())
			continue;
		for (u32 pc : pit->second)
		{
			const auto bit = m_blocks.find(pc);
			if (bit == m_blocks.end())
				continue;
			const u32 block_end = pc + bit->second.guest_bytes;
			if (pc < end && addr < block_end)
				doomed.push_back(pc);
		}
	}

	std::sort(doomed.begin(), doomed.end());
	doomed.erase(std::unique(doomed.begin(), doomed.end()), doomed.end());

	for (u32 pc : doomed)
	{
		const auto bit = m_blocks.find(pc);
		if (bit == m_blocks.end())
			continue;
		RemoveFromPages(pc, bit->second.guest_bytes);
		m_blocks.erase(bit);
	}
}

u8* ArmBlockMap::Find(u32 pc) const
{
	const auto it = m_blocks.find(pc);
	return it == m_blocks.end() ? nullptr : it->second.code;
}

void ArmBlockMap::Insert(u32 pc, u8* code, u32 guest_bytes)
{
	if (!guest_bytes)
		guest_bytes = 4;

	const auto it = m_blocks.find(pc);
	if (it != m_blocks.end())
		RemoveFromPages(pc, it->second.guest_bytes);

	m_blocks[pc] = Entry{code, guest_bytes};
	AddToPages(pc, guest_bytes);
}
