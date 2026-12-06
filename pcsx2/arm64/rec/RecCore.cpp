// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "arm64/rec/RecCore.h"

void ArmBlockMap::Reset()
{
	m_blocks.clear();
}

void ArmBlockMap::Invalidate(u32 addr, u32 size_bytes)
{
	if (size_bytes == 0)
		size_bytes = 4;

	const u32 end = addr + size_bytes;
	for (auto it = m_blocks.begin(); it != m_blocks.end();)
	{
		const u32 block = it->first;
		const u32 block_end = block + it->second.guest_bytes;
		if (block < end && addr < block_end)
			it = m_blocks.erase(it);
		else
			++it;
	}
}

u8* ArmBlockMap::Find(u32 pc) const
{
	const auto it = m_blocks.find(pc);
	return it == m_blocks.end() ? nullptr : it->second.code;
}

void ArmBlockMap::Insert(u32 pc, u8* code, u32 guest_bytes)
{
	m_blocks[pc] = Entry{code, guest_bytes ? guest_bytes : 4};
}
