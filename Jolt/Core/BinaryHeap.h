// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#pragma once

JPH_NAMESPACE_BEGIN

/// Push a new element into a binary max-heap.
/// [inBegin, inEnd - 1) must be a a valid heap. Element inEnd - 1 will be inserted into the heap. The heap will be [inBegin, inEnd) after this call.
/// inPred is a function that returns true if the first element is less or equal than the second element.
/// See: https://en.wikipedia.org/wiki/Binary_heap
template <typename Iterator, typename Pred>
void BinaryHeapPush(Iterator inBegin, Iterator inEnd, Pred inPred)
{
	using diff_t = typename std::iterator_traits<Iterator>::difference_type;
	using elem_t = typename std::iterator_traits<Iterator>::value_type;

	// New heap size
	diff_t count = std::distance(inBegin, inEnd);

	// Start from the last element, we keep it aside and move the parents down into the hole it leaves behind instead of swapping it with every parent
	diff_t current = count - 1;
	elem_t new_elem = std::move(*(inBegin + current));
	while (current > 0)
	{
		// Get parent element
		diff_t parent = (current - 1) >> 1;
		elem_t &parent_elem = *(inBegin + parent);

		// Sort them so that the parent is larger than the child
		if (inPred(parent_elem, new_elem))
		{
			*(inBegin + current) = std::move(parent_elem);
			current = parent;
		}
		else
		{
			// When there's no change, we're done
			break;
		}
	}

	// Put the new element in the hole
	*(inBegin + current) = std::move(new_elem);
}

/// Pop an element from a binary max-heap.
/// [inBegin, inEnd) must be a valid heap. The largest element will be removed from the heap. The heap will be [inBegin, inEnd - 1) after this call.
/// inPred is a function that returns true if the first element is less or equal than the second element.
/// See: https://en.wikipedia.org/wiki/Binary_heap
template <typename Iterator, typename Pred>
void BinaryHeapPop(Iterator inBegin, Iterator inEnd, Pred inPred)
{
	using diff_t = typename std::iterator_traits<Iterator>::difference_type;
	using elem_t = typename std::iterator_traits<Iterator>::value_type;

	// Begin by moving the highest element to the end, this is the popped element
	// The element that was at the end is kept aside, it will be sifted down from the root
	elem_t last_elem = std::move(*(inEnd - 1));
	*(inEnd - 1) = std::move(*inBegin);

	// New heap size
	diff_t count = std::distance(inBegin, inEnd) - 1;

	// Start from the root, instead of swapping the element with the largest child at every step we move the children up into the hole it leaves behind
	diff_t hole = 0;
	for (;;)
	{
		// Get first child
		diff_t child = (hole << 1) + 1;

		// Check if we're beyond the end of the heap, if so the 2nd child is also beyond the end
		if (child >= count)
			break;

		// The largest element is the element that we're sifting down (stored at the hole) unless one of the children is bigger
		diff_t largest = hole;

		// Check if first child is bigger, if so select it
		if (inPred(last_elem, *(inBegin + child)))
			largest = child;

		// Switch to the second child
		++child;

		// Check if second child is bigger, if so select it
		if (child < count && inPred(largest == hole? last_elem : *(inBegin + largest), *(inBegin + child)))
			largest = child;

		// If there was no change, we're done
		if (largest == hole)
			break;

		// Move the largest child up into the hole
		*(inBegin + hole) = std::move(*(inBegin + largest));
		hole = largest;
	}

	// Put the element in the hole
	*(inBegin + hole) = std::move(last_elem);
}

JPH_NAMESPACE_END
